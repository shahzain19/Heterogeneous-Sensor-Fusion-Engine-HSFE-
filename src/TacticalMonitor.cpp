#include "HSFE/Network.hpp"
#include "HSFE/Protocol.hpp"
#include <iostream>
#include <vector>
#include <deque>
#include <cmath>
#include <iomanip>
#include <csignal>

using namespace hsfe;

bool running = true;
void signal_handler(int) { running = false; }

struct Point {
    int r, c;
};

void clear_screen() { std::cout << "\033[2J\033[H"; }
void move_cursor(int r, int c) { std::cout << "\033[" << r << ";" << c << "H"; }
void set_color(int code) { std::cout << "\033[" << code << "m"; }
void reset_color() { std::cout << "\033[0m"; }

int main() {
    std::signal(SIGINT, signal_handler);

    UDPServer receiver(5006);
    std::deque<TrackPacket> history;
    const int max_history = 20;

    const int width = 80;
    const int height = 40;
    const double range = 5000.0; // 5km fixed scale

    clear_screen();

    while (running) {
        TrackPacket tp;
        int n = receiver.receive(&tp, sizeof(tp));
        if (n != sizeof(tp)) continue;

        history.push_back(tp);
        if (history.size() > max_history) history.pop_front();

        clear_screen();
        
        // Draw Frame
        set_color(34); // Blue
        for (int i = 0; i < width + 2; ++i) { move_cursor(1, i + 1); std::cout << "-"; move_cursor(height + 2, i + 1); std::cout << "-"; }
        for (int i = 0; i < height + 2; ++i) { move_cursor(i + 1, 1); std::cout << "|"; move_cursor(i + 1, width + 2); std::cout << "|"; }
        reset_color();

        // Draw History (Trail)
        set_color(32); // Green
        for (size_t i = 0; i < history.size(); ++i) {
            const auto& h = history[i];
            int r = (height / 2) - static_cast<int>((h.y / range) * (height / 2)) + 1;
            int c = (width / 2) + static_cast<int>((h.x / range) * (width / 2)) + 1;
            
            if (r > 1 && r <= height + 1 && c > 1 && c <= width + 1) {
                move_cursor(r, c);
                if (i == history.size() - 1) {
                    set_color(31); // Red for current
                    std::cout << "X";
                    set_color(32);
                } else {
                    std::cout << ".";
                }
            }
        }
        reset_color();

        // Draw Telemetry
        move_cursor(2, width + 5); std::cout << "--- TACTICAL MONITOR ---";
        move_cursor(4, width + 5); std::cout << "Target ID: T-001";
        move_cursor(5, width + 5); std::cout << "Pos X: " << std::fixed << std::setprecision(1) << tp.x << " m";
        move_cursor(6, width + 5); std::cout << "Pos Y: " << std::fixed << std::setprecision(1) << tp.y << " m";
        move_cursor(7, width + 5); std::cout << "Pos Z: " << std::fixed << std::setprecision(1) << tp.z << " m";
        
        double speed = std::sqrt(tp.vx*tp.vx + tp.vy*tp.vy + tp.vz*tp.vz);
        move_cursor(9, width + 5); std::cout << "Speed: " << speed * 3.6 << " km/h";
        move_cursor(10, width + 5); std::cout << "Variance: " << tp.pos_variance << " m^2";

        if (tp.pos_variance < 50.0) {
            move_cursor(12, width + 5); set_color(32); std::cout << "STATUS: TRACK LOCKED"; reset_color();
        } else {
            move_cursor(12, width + 5); set_color(33); std::cout << "STATUS: ACQUIRING..."; reset_color();
        }

        move_cursor(height + 4, 1);
        std::cout << "Grid Scale: 1 character = " << (range / (width/2)) << " meters" << std::flush;
    }

    clear_screen();
    return 0;
}
