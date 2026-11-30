// safety_replay —— 把录制的 `SafetyInputs` 序列**离线重跑**生产判定类，并逐拍对拍。
// 配套规范要求「录制的输入序列离线重跑」与在线**逐拍一致**。

#include <iostream>
#include <string>

#include "safety_replay_lib.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "用法: safety_replay <trace.jsonl> [--verbose]\n";
    return 2;
  }
  const std::string path = argv[1];
  const bool verbose = (argc > 2 && std::string(argv[2]) == "--verbose");

  const auto rep = agc_ground::replay::runTraceFile(path, verbose);
  if (!rep.io_ok || !rep.error.empty()) {
    std::cerr << rep.error << "\n";
    return 2;
  }
  for (const auto & msg : rep.mismatches) {
    std::cout << "  不一致 " << msg << "\n";
  }

  std::cout << "样本 " << rep.total << " 拍，footer=" << rep.footer_samples
            << "，地图 " << rep.map_count << " 幅，digest=" << rep.digest_hex << "\n"
            << "  有在线期望：" << (rep.total - rep.missing_expect) << " 拍\n"
            << "  完全一致：" << rep.matched << " 拍\n"
            << "  状态不一致：" << rep.state_mismatch << " 拍\n"
            << "  原因不一致：" << rep.reason_mismatch << " 拍\n"
            << "  速度不一致：" << rep.speed_mismatch << " 拍\n"
            << "  双源标志不一致：" << rep.flag_mismatch << " 拍\n"
            << "  无在线期望（未收到状态话题）：" << rep.missing_expect << " 拍\n";

  if (rep.passed()) {
    std::cout << "PASS：离线重放与在线**逐拍一致**（喂同一输入，生产判定类给出同一状态）\n";
    return 0;
  }
  if (rep.matched == 0 && rep.state_mismatch == 0 && rep.reason_mismatch == 0 &&
    rep.speed_mismatch == 0 && rep.flag_mismatch == 0)
  {
    std::cout << "FAIL：没有任何可比对的样本（录制里没有安全层状态）\n";
    return 1;
  }
  std::cout << "FAIL：存在不一致拍\n";
  return 1;
}
