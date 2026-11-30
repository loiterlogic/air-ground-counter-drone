// Read an intact task_manager trace and compare actual pure-core results, with no ROS I/O.
#include <iostream>
#include <string_view>

#include "agc_task/core_replay_trace.hpp"

namespace
{
using namespace agc_task;
using namespace agc_task::core_replay;

bool end(std::istream & in) {return (in >> std::ws).eof();}

int invalid(size_t seq, const char * detail)
{
  std::cerr << "MISSING_INPUT record=" << seq << ' ' << detail << '\n';
  return 2;
}

struct Diff
{
  size_t samples{0};
  size_t mismatches{0};

  template<typename T> bool compare(std::istream & in, size_t seq, const T & actual)
  {
    std::string marker;
    if (!(in >> marker) || marker != "=>") {return false;}
    std::ostringstream encoded;
    setup(encoded);
    write_fields(encoded, actual);
    std::istringstream tokens(encoded.str());
    std::string observed, expected;
    bool changed = false;
    size_t field = 0;
    while (tokens >> observed) {
      if (!(in >> expected)) {return false;}
      ++field;
      if (expected != observed) {
        std::cout << "DIFF record=" << seq << " field=" << field << " online=" << expected <<
          " replay=" << observed << '\n';
        changed = true;
      }
    }
    ++samples;
    if (changed) {++mismatches;}
    return true;
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3 || (std::string_view(argv[2]) != "task" && std::string_view(argv[2]) != "startup")) {
    std::cerr << "usage: task_core_replay <core_replay.trace> task|startup\n";
    return 2;
  }
  const bool task = std::string_view(argv[2]) == "task";
  std::ifstream input(argv[1]);
  input.imbue(std::locale::classic());
  std::string line, event;
  if (!std::getline(input, line)) {return invalid(0, "missing trace header");}
  const bool legacy = line == "AGC_CORE_TRACE 1";
  if (legacy && !task) {return invalid(0, "startup trace v1 requires the recording revision");}
  if ((!legacy && line != kHeader) || !std::getline(input, line)) {
    return invalid(0, "missing trace header/config");
  }
  std::istringstream cfg_line(line);
  cfg_line.imbue(std::locale::classic());
  StartTxConfig config;
  if (!(cfg_line >> event) || event != "start_config" || !read_fields(cfg_line, config) ||
    !end(cfg_line))
  {
    return invalid(0, "invalid startup configuration");
  }
  TaskFsm fsm;
  StartTransaction start(config);
  Diff diff;
  size_t seq = 0, count = 0;
  bool footer = false;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    if (line.rfind("footer ", 0) == 0) {
      if (!(row >> event >> count) || count != seq || !end(row) || std::getline(input, line)) {
        return invalid(seq, "invalid footer or trailing records");
      }
      footer = true;
      break;
    }
    if (!(row >> count >> event) || count != ++seq) {return invalid(seq, "broken event order");}
    if (event == "task_force") {
      unsigned state;
      if (!(row >> state) || state > task_state::INFRA_FAILURE) {return invalid(seq, "invalid state");}
      fsm.force_state(static_cast<uint8_t>(state));
    } else if (event == "task_reset_dwell") {
      fsm.reset_dwell();
    } else if (event == "task_reset_episode") {
      fsm.reset_episode();
    } else if (event == "task_step") {
      TaskFsmInputs in;
      if (!read_fields(row, in)) {return invalid(seq, "incomplete TaskFsm inputs");}
      if (task && !diff.compare(row, seq, fsm.step(in))) {return invalid(seq, "no task expectation");}
      if (!task) {continue;}
    } else if (event == "start_cancel") {
      std::string message;
      if (!read(row, message)) {return invalid(seq, "missing cancel message");}
      if (!task && !diff.compare(row, seq, start.cancel(message))) {
        return invalid(seq, "no startup expectation");
      }
      if (task) {continue;}
    } else if (event == "start_begin" || event == "start_tick" || event == "start_service") {
      unsigned status = 0;
      uint64_t token = 0;
      ResetCommit commit;
      if (event == "start_service" && (!(row >> token >> status) || status > 2)) {
        return invalid(seq, "missing service token/result");
      }
      if (event == "start_service" && !legacy && !(row >> commit.epoch >> commit.sim_ns)) {
        return invalid(seq, "missing reset receipt fields");
      }
      StartTxSnapshot in;
      if (!read_fields(row, in)) {return invalid(seq, "incomplete startup inputs");}
      if (task) {continue;}
      const auto effects = event == "start_begin" ? start.begin(in) : event == "start_tick" ?
        start.tick(in) : start.on_service_result(token, static_cast<ServiceCallStatus>(status), in,
          commit);
      if (!diff.compare(row, seq, effects)) {return invalid(seq, "no startup expectation");}
    } else {
      return invalid(seq, "unrecognized event");
    }
    if (!end(row)) {return invalid(seq, "unexpected trailing fields");}
  }
  if (!footer || diff.samples == 0) {return invalid(seq, "incomplete trace or no selected-core calls");}
  std::cout << "samples=" << diff.samples << " mismatches=" << diff.mismatches << '\n';
  return diff.mismatches ? 1 : 0;
}
