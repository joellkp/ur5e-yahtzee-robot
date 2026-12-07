#pragma once

#include <array>

void finish(int player_count, const int scoreboard[][13]);
void display_dice(const std::array<int, 5> & dice);
void display_scoreboard(const int scores[13], int player);
int calculate_points(int field, const std::array<int, 5> & dice);
