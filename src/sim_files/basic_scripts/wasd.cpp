// Klavyeyle tekne kontrolu. Simulasyon acikken ayri bir terminalde:
//   ros2 run sim_files wasd
//
// Terminal tusun birakildigini bildirmedigi icin itki kademelidir: her basis degeri degistirir,
// deger yeni bir tusa kadar korunur. Cikista (Q, Ctrl+C, terminalin kapanmasi) motorlar durdurulur.

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace
{
constexpr double kForwardStep = 2.0;  // N, W/S basina
constexpr double kTurnStep = 1.0;     // N, A/D basina
constexpr double kMaxForward = 14.0;  // N, motor basina
constexpr double kMaxTurn = 5.0;      // N; toplam 19 N'u gecmez (30 N'da tekne devrilebiliyor)

volatile std::sig_atomic_t g_quit = 0;
void on_signal(int) {g_quit = 1;}

// Tuslari Enter beklemeden okur, cikista terminali eski haline getirir
class RawTerminal
{
public:
  RawTerminal()
  {
    ok_ = tcgetattr(STDIN_FILENO, &old_) == 0;
    if (!ok_) {return;}
    termios raw = old_;
    raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    ok_ = tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
  }
  ~RawTerminal()
  {
    if (ok_) {tcsetattr(STDIN_FILENO, TCSANOW, &old_);}
  }
  RawTerminal(const RawTerminal &) = delete;
  RawTerminal & operator=(const RawTerminal &) = delete;
  bool ok() const {return ok_;}

private:
  termios old_{};
  bool ok_{false};
};
}  // namespace

int main(int argc, char ** argv)
{
  // Ctrl+C'de once motorlari durdurabilmek icin sinyalleri rclcpp degil biz yakaliyoruz
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGHUP, on_signal);

  RawTerminal terminal;
  if (!terminal.ok()) {
    std::fprintf(stderr, "wasd bir terminalde calistirilmali: ros2 run sim_files wasd\n");
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<rclcpp::Node>("wasd");
  using Float64 = std_msgs::msg::Float64;
  auto left_pub = node->create_publisher<Float64>("/model/boat/joint/left_prop_joint/cmd_thrust", 10);
  auto right_pub =
    node->create_publisher<Float64>("/model/boat/joint/right_prop_joint/cmd_thrust", 10);
  auto send = [&](double left, double right) {
      Float64 msg;
      msg.data = left;
      left_pub->publish(msg);
      msg.data = right;
      right_pub->publish(msg);
    };

  std::printf(
    "\nW/S: ileri/geri   A/D: sola/saga   C: duz git   Bosluk: dur   Q: cik\n\n");

  double forward = 0.0;
  double turn = 0.0;  // + sola

  while (!g_quit && rclcpp::ok()) {
    pollfd fd{STDIN_FILENO, POLLIN, 0};
    if (poll(&fd, 1, 100) > 0) {
      char keys[64];
      const ssize_t n = read(STDIN_FILENO, keys, sizeof(keys));
      if (n <= 0) {break;}  // terminal kapandi
      for (ssize_t i = 0; i < n; ++i) {
        if (keys[i] == '\x1b') {break;}  // ok tuslari "ESC [ A" gonderir, A sanilmasin
        switch (std::tolower(static_cast<unsigned char>(keys[i]))) {
          case 'w': forward += kForwardStep; break;
          case 's': forward -= kForwardStep; break;
          case 'a': turn += kTurnStep; break;
          case 'd': turn -= kTurnStep; break;
          case 'c': turn = 0.0; break;
          case ' ': forward = turn = 0.0; break;
          case 'q': g_quit = 1; break;
          default: break;
        }
        forward = std::clamp(forward, -kMaxForward, kMaxForward);
        turn = std::clamp(turn, -kMaxTurn, kMaxTurn);
      }
    }
    if (g_quit) {break;}

    const double left = forward - turn;
    const double right = forward + turn;
    send(left, right);
    std::printf("\rSol: %+6.1f N   Sag: %+6.1f N   ", left, right);
    if (left_pub->get_subscription_count() == 0) {
      std::printf("(simulasyon bekleniyor)");
    } else {
      std::printf("                       ");
    }
    std::fflush(stdout);
  }

  // Gazebo son komutu korur; sifir gondermeden cikilirsa tekne gitmeye devam eder
  for (int i = 0; i < 5; ++i) {
    send(0.0, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::printf("\nMotorlar durduruldu.\n");
  rclcpp::shutdown();
  return 0;
}
