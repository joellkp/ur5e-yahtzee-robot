// Scoring and terminal presentation adapted from the original Apache-2.0 cpp_kniffel package.
#include "scoring.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>

namespace
{
constexpr int bonus_threshold = 63;
constexpr int upper_bonus = 35;

int earned_points(const int * first, const int * last)
{
  return std::accumulate(first, last, 0,
    [](int total, int score) {return total + std::max(0, score);});
}

int total_score(const int scores[13])
{
  const int upper = earned_points(scores + 1, scores + 7);
  return earned_points(scores, scores + 13) + (upper >= bonus_threshold ? upper_bonus : 0);
}

std::string score_text(int score)
{
  if (score == -2) {
    return "_x";
  }
  if (score == -1) {
    return "__";
  }
  return (score < 10 ? "_" : "") + std::to_string(score);
}
}  // namespace

void finish(int player_count, const int scoreboard[][13])
{
  int best_score = -1;
  int winner = 0;
  bool tied = false;
  std::cout << "\nGewinner wird ermittelt...\n\n";
  for (int i = 0; i < player_count; ++i) {
    const int score = total_score(scoreboard[i]);
    std::cout << "Spieler " << i + 1 << " hat " << score << " Punkte erreicht.\n";
    if (score > best_score) {
      best_score = score;
      winner = i + 1;
      tied = false;
    } else if (score == best_score) {
      tied = true;
    }
  }
  if (tied) {
    std::cout << "\nDamit hat kein Spieler die Partie gewonnen!\n";
  } else {
    std::cout << "\nDamit hat Spieler " << winner << " die Partie gewonnen!\n";
  }
}

void display_dice(const std::array<int, 5> & dice)
{
  std::cout << "Die Wuerfel zeigen: ";
  for (const int value : dice) {
    std::cout << value << ' ';
  }
  std::cout << '\n';
}

void display_scoreboard(const int scores[13], int player)
{
  static constexpr std::array<const char *, 13> labels = {
    "_0__CHANCE______", "_1__EINSER______", "_2__ZWEIER______", "_3__DREIER______",
    "_4__VIERER______", "_5__FUENFER_____", "_6__SECHSER_____", "_7__DREIERPASCH_",
    "_8__VIERERPASCH_", "_9__FULLHOUSE___", "_10_KL_STRASSE__", "_11_GR_STRASSE__",
    "_12_KNIFFEL_____"};
  const auto show_field = [&](int field) {
      std::cout << '|' << labels[field] << "|_______" << score_text(scores[field]) << "_______|\n";
    };
  const auto show_total = [](const char * label, int points) {
      std::cout << '|' << label << "|______" << std::setfill('_') << std::setw(3)
                << points << std::setfill(' ') << "_______|\n";
    };

  std::cout << "___________________________________\n"
            << "|____SPIELER_____|________" << player << "_______|\n"
            << "|________________|________________|\n";
  for (int field = 1; field <= 6; ++field) {
    show_field(field);
  }
  const int upper = earned_points(scores + 1, scores + 7);
  const bool bonus = upper >= bonus_threshold;
  std::cout << "|________________|________________|\n"
            << "|____BONUS_______|______" << (bonus ? "+35" : "___") << "_______|\n";
  show_total("____OBEN________", upper + (bonus ? upper_bonus : 0));
  std::cout << "|________________|________________|\n|----------------|----------------|\n";
  for (int field = 7; field <= 12; ++field) {
    show_field(field);
  }
  show_field(0);
  std::cout << "|________________|________________|\n";
  show_total("____GESAMT______", total_score(scores));
}

int calculate_points(int field, const std::array<int, 5> & dice)
{
  std::array<int, 7> counts{};
  for (const int value : dice) {
    if (value < 1 || value > 6) {
      return -1;
    }
    ++counts[value];
  }
  if (field >= 1 && field <= 6) {
    return field * counts[field];
  }

  const int sum = std::accumulate(dice.begin(), dice.end(), 0);
  const int largest_group = *std::max_element(counts.begin(), counts.end());
  switch (field) {
    case 0:
      return sum;
    case 7:
      return largest_group >= 3 ? sum : -1;
    case 8:
      return largest_group >= 4 ? sum : -1;
    case 9:
      return largest_group == 3 && std::find(counts.begin(), counts.end(), 2) != counts.end()
        ? 25 : -1;
    case 10:
    case 11: {
      int run = 0;
      const int required = field == 10 ? 4 : 5;
      for (int value = 1; value <= 6; ++value) {
        run = counts[value] ? run + 1 : 0;
        if (run == required) {
          return field == 10 ? 30 : 40;
        }
      }
      return -1;
    }
    case 12:
      return largest_group == 5 ? 50 : -1;
    default:
      return -1;
  }
}
