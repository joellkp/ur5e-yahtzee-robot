#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <future>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "arm_control_interface/action/arm_control.hpp"
#include "arm_control_interface/msg/die.hpp"
#include "arm_control_interface/srv/detect_dice.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "scoring.hpp"

using namespace std::chrono_literals;
using ArmControl = arm_control_interface::action::ArmControl;
using DetectDice = arm_control_interface::srv::DetectDice;
using Detection = DetectDice::Response;
using Die = arm_control_interface::msg::Die;

namespace
{
volatile std::sig_atomic_t interrupted = 0;

void on_signal(int)
{
  interrupted = 1;
}

std::optional<int> parse_integer(std::string_view input)
{
  if (input.empty()) {
    return std::nullopt;
  }
  int number = 0;
  const auto [end, error] = std::from_chars(input.data(), input.data() + input.size(), number);
  if (error == std::errc{} && end == input.data() + input.size()) {
    return number;
  }
  return std::nullopt;
}

int read_count(const char * prompt, int maximum)
{
  std::string input;
  while (!interrupted) {
    std::cout << prompt;
    if (!(std::cin >> input) || interrupted) {
      break;
    }
    const auto value = parse_integer(input);
    if (value && *value >= 1 && *value <= maximum) {
      return *value;
    }
    std::cout << "Ungueltige Eingabe. Erneut versuchen.\n";
  }
  throw std::runtime_error("Spiel abgebrochen.");
}

double distance(const Die & a, const Die & b)
{
  return std::hypot(a.top_center.x - b.top_center.x, a.top_center.y - b.top_center.y,
    a.top_center.z - b.top_center.z);
}

class KniffelClient : public rclcpp::Node
{
public:
  KniffelClient() : Node("kniffel_client")
  {
    base_ = declare_parameter<std::string>("base_frame", "base_link");
    matching_tolerance_ = declare_parameter("matching_tolerance_m", 0.008);
    const auto die_size = declare_parameter("die_size", 0.022);
    if (!(matching_tolerance_ > 0.0 && matching_tolerance_ < die_size / 2)) {
      throw std::runtime_error("Die matching tolerance must be smaller than half a die.");
    }
    arm_ = rclcpp_action::create_client<ArmControl>(this, "arm_control");
    detector_ = create_client<DetectDice>("detect_dice");
  }

  std::array<int, 5> collect_turn(bool first_turn)
  {
    if (!detector_->wait_for_service(3s)) {
      throw std::runtime_error("Wuerfelerkennung nicht erreichbar.");
    }
    // Each successful pickup already returns the arm to the observation pose.
    if (first_turn) {
      move("observe");
    }
    detect_after(now(), 0);
    move("roll");
    auto snapshot = detect_after(now(), 5);
    std::array<int, 5> dice{};
    for (std::size_t i = 0; i < dice.size(); ++i) {
      const auto picked = snapshot->dice.front();
      move("pick_die", snapshot.get());
      const auto remaining = detect_after(now(), dice.size() - i - 1);
      confirm_removal(snapshot->dice, remaining->dice);
      dice[i] = picked.value;
      snapshot = remaining;
    }
    std::cout << "Sind alle fuenf Wuerfel im Becher? (j/n): ";
    std::string answer;
    if (!(std::cin >> answer) || interrupted || (answer != "j" && answer != "J")) {
      throw std::runtime_error("Becherinhalt nicht bestaetigt. Zug ohne Wertung beendet.");
    }
    std::sort(dice.begin(), dice.end());
    return dice;
  }

private:
  template<typename Future>
  bool wait(Future & future, std::chrono::steady_clock::duration timeout, bool allow_interrupt = true)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while ((!allow_interrupt || !interrupted) && rclcpp::ok() &&
      std::chrono::steady_clock::now() < deadline)
    {
      const auto result = rclcpp::spin_until_future_complete(get_node_base_interface(), future, 50ms);
      if (result != rclcpp::FutureReturnCode::TIMEOUT) {
        return result == rclcpp::FutureReturnCode::SUCCESS;
      }
    }
    return future.wait_for(0s) == std::future_status::ready;
  }

  void move(const std::string & action, const Detection * detection = nullptr)
  {
    if (interrupted || !arm_->wait_for_action_server(3s) || interrupted) {
      throw std::runtime_error("Arm-Action nicht erreichbar oder Spiel abgebrochen.");
    }
    ArmControl::Goal goal;
    goal.action = action;
    if (detection) {
      goal.goal.header = detection->header;
      goal.goal.pose.position = detection->dice.front().top_center;
      goal.goal.pose.orientation.w = 1;
    }
    rclcpp_action::Client<ArmControl>::SendGoalOptions options;
    options.feedback_callback = [](auto, const auto feedback) {
        std::cout << "UR5e  " << feedback->status << '\n';
      };
    auto pending = arm_->async_send_goal(goal, options);
    const bool late = !wait(pending, 5s);
    if (late) {
      std::cerr << "Zielbestaetigung ausstehend. Abbruch wird geklaert.\n";
      if (!wait(pending, 15s, false)) {
        throw std::runtime_error("Roboterzustand unbekannt. Zelle vor dem Neustart pruefen.");
      }
    }
    const auto handle = pending.get();
    if (!handle) {
      throw std::runtime_error("Arm hat die Action " + action + " abgelehnt.");
    }
    auto result = arm_->async_get_result(handle);
    if (late || !wait(result, 8min)) {
      if (result.wait_for(0s) != std::future_status::ready && rclcpp::ok()) {
        try {
          auto cancel_request = arm_->async_cancel_goal(handle);
          wait(cancel_request, 3s, false);
        } catch (const std::exception & error) {
          std::cerr << "Abbruchanfrage fehlgeschlagen: " << error.what() << '\n';
        }
      }
      if (!wait(result, 10s, false)) {
        throw std::runtime_error("Kein Endstatus. Roboterzustand unbekannt. Zelle pruefen.");
      }
      const auto terminal = result.get();
      switch (terminal.code) {
        case rclcpp_action::ResultCode::CANCELED:
          throw std::runtime_error("Arm hat den Abbruch bestaetigt. Zelle pruefen.");
        case rclcpp_action::ResultCode::SUCCEEDED:
          throw std::runtime_error("Arm hat die Bewegung bereits abgeschlossen. Spiel beendet.");
        case rclcpp_action::ResultCode::ABORTED:
          throw std::runtime_error(terminal.result ? terminal.result->status : "Arm meldet Fehler.");
        default:
          throw std::runtime_error("Unbekannter Endstatus. Zelle pruefen.");
      }
    }
    const auto completed = result.get();
    if (completed.code != rclcpp_action::ResultCode::SUCCEEDED ||
      !completed.result || !completed.result->success)
    {
      throw std::runtime_error(completed.result ? completed.result->status : "Arm-Action fehlgeschlagen.");
    }
  }

  Detection::SharedPtr detect_after(const rclcpp::Time & after, std::size_t expected)
  {
    if (interrupted) {
      throw std::runtime_error("Spiel abgebrochen.");
    }
    auto request = std::make_shared<DetectDice::Request>();
    request->after = after;
    auto future = detector_->async_send_request(request);
    if (!wait(future, 15s)) {
      detector_->remove_pending_request(future);
      throw std::runtime_error("Keine rechtzeitige Antwort der Wuerfelerkennung.");
    }
    auto response = future.get();
    if (!response->success) {
      throw std::runtime_error("Wuerfelerkennung fehlgeschlagen. " + response->status);
    }
    if (response->header.frame_id != base_ || rclcpp::Time(response->header.stamp) <= after ||
      response->dice.size() != expected)
    {
      throw std::runtime_error("Unerwartetes Kamerabild. Erwartete Wuerfel: " +
        std::to_string(expected) + ", gefunden: " + std::to_string(response->dice.size()) + ".");
    }
    for (std::size_t i = 0; i < response->dice.size(); ++i) {
      const auto & die = response->dice[i];
      if (die.value < 1 || die.value > 6 || !std::isfinite(die.top_center.x) ||
        !std::isfinite(die.top_center.y) || !std::isfinite(die.top_center.z))
      {
        throw std::runtime_error("Ungueltige Wuerfeldaten.");
      }
      for (std::size_t j = 0; j < i; ++j) {
        if (distance(die, response->dice[j]) <= 2 * matching_tolerance_) {
          throw std::runtime_error("Benachbarte Wuerfel sind nicht eindeutig trennbar.");
        }
      }
    }
    return response;
  }

  void confirm_removal(const std::vector<Die> & before, const std::vector<Die> & after) const
  {
    std::vector<bool> matched(before.size(), false);
    for (const auto & seen : after) {
      const auto match = std::find_if(before.begin(), before.end(), [&](const Die & old) {
        return seen.value == old.value && distance(seen, old) <= matching_tolerance_;
      });
      if (match == before.end() || match == before.begin() || matched[match - before.begin()]) {
        throw std::runtime_error("Entnahme des erwarteten Wuerfels nicht plausibel. Spielfeld pruefen.");
      }
      matched[match - before.begin()] = true;
    }
  }

  std::string base_;
  double matching_tolerance_;
  rclcpp_action::Client<ArmControl>::SharedPtr arm_;
  rclcpp::Client<DetectDice>::SharedPtr detector_;
};

void play(KniffelClient & robot)
{
  const auto players = read_count("Spieleranzahl eingeben (1-4): ", 4);
  const auto rounds = read_count("Rundenanzahl eingeben (1-13): ", 13);
  int scores[4][13];
  for (auto & board : scores) {
    std::fill_n(board, 13, -1);
  }
  std::cout << "Spiel wird mit " << players << " Spielern und " << rounds << " Runden gestartet.\n";
  for (int round = 1; round <= rounds; ++round) {
    std::cout << "\nRunde " << round << " beginnt.\n";
    for (int player = 1; player <= players; ++player) {
      std::cout << "\nSpieler " << player << " ist am Zug.\n";
      const auto dice = robot.collect_turn(round == 1 && player == 1);
      auto & board = scores[player - 1];
      display_scoreboard(board, player);
      display_dice(dice);

      for (;;) {
        std::cout << "Zug eingeben: ";
        std::string input;
        if (!(std::cin >> input) || interrupted) {
          finish(players, scores);
          return;
        }
        if (input == "finish" || input == "f") {
          finish(players, scores);
          return;
        }
        const bool strike = input.front() == 'd';
        const auto field = parse_integer(std::string_view(input).substr(strike ? 1 : 0));
        if (!field || *field < 0 || *field >= 13) {
          std::cerr << "Ungueltige Eingabe. Erneut versuchen.\n";
          continue;
        }
        if (board[*field] != -1) {
          std::cerr << "Das Feld ist bereits benutzt worden!\n";
          continue;
        }
        if (strike) {
          board[*field] = -2;
          std::cout << "Das Feld [" << *field << "] wurde gestrichen.\n";
          break;
        }
        const auto points = calculate_points(*field, dice);
        if (points >= 0) {
          board[*field] = points;
          std::cout << "Erfolgreich " << points << " auf Feld " << *field << " geschrieben.\n";
          break;
        }
        std::cerr << "Ungueltiger Zug. Erneut versuchen.\n";
      }
    }
  }
  finish(players, scores);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  int status = 0;
  try {
    auto game = std::make_shared<KniffelClient>();
    play(*game);
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\nSpiel beendet. Kein weiterer Wurf angefordert.\n";
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
