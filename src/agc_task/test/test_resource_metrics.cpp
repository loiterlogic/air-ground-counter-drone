// resource_metrics 离线单测：/proc 与 nvidia-smi 解析、节点归类、分位数与 JSON 序列化。
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "agc_task/resource_metrics.hpp"

using agc_task::classifyProcessLabel;
using agc_task::GpuSample;
using agc_task::parseJsonNumberField;
using agc_task::parseNvidiaSmiCsv;
using agc_task::parseProcCmdline;
using agc_task::parseProcMeminfo;
using agc_task::parseProcPidStat;
using agc_task::parseProcStatCpu;
using agc_task::ResourceMetricsCollector;

TEST(ResourceMetrics, ParsesProcStatAndMeminfo)
{
  const auto cpu = parseProcStatCpu(
    "cpu  100 10 40 800 50 5 5 0 0 0\n"
    "cpu0 50 5 20 400 25 2 2 0 0 0\n");
  ASSERT_TRUE(cpu.has_value());
  EXPECT_EQ(cpu->busy_ticks, 160ULL);
  EXPECT_EQ(cpu->total_ticks, 1010ULL);

  const auto mem = parseProcMeminfo(
    "MemTotal:       16384000 kB\n"
    "MemFree:         2048000 kB\n"
    "MemAvailable:    8192000 kB\n");
  ASSERT_TRUE(mem.has_value());
  EXPECT_NEAR(mem->total_mb, 16000.0, 1e-6);
  EXPECT_NEAR(mem->available_mb, 8000.0, 1e-6);
  EXPECT_NEAR(mem->used_mb, 8000.0, 1e-6);
}

TEST(ResourceMetrics, ParsesProcPidStatWithSpacesAndParensInComm)
{
  const std::string line =
    "171830 (gz sim (server)) S 171825 171802 171802 0 -1 4194304 1 0 0 0 "
    "1200 350 0 0 20 0 12 0 9999 100000 5120 18446744073709551615";
  const auto st = parseProcPidStat(line);
  ASSERT_TRUE(st.has_value());
  EXPECT_EQ(st->pid, 171830);
  EXPECT_EQ(st->comm, "gz sim (server)");
  EXPECT_EQ(st->pgrp, 171802);
  EXPECT_EQ(st->utime, 1200ULL);
  EXPECT_EQ(st->stime, 350ULL);
  EXPECT_EQ(st->rss_pages, 5120LL);
}

TEST(ResourceMetrics, ClassifiesRosNodesPx4AgentAndGazebo)
{
  EXPECT_EQ(
    classifyProcessLabel(
      {"/home/chen/AGC/install/agc_perception/lib/agc_perception/nadir_projection",
       "--ros-args", "-r", "__node:=nadir_projection"},
      "nadir_projectio"),
    "nadir_projection");
  EXPECT_EQ(
    classifyProcessLabel(
      {"/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4",
       "-i", "1", "-w", "/tmp/instance_1"},
      "px4"),
    "px4_1");
  EXPECT_EQ(
    classifyProcessLabel(
      {"/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4",
       "-w", "/tmp/px4/instance_0"},
      "px4"),
    "px4_0");
  EXPECT_EQ(
    classifyProcessLabel(
      {"/home/chen/AGC/toolchain/Micro-XRCE-DDS-Agent/MicroXRCEAgent", "udp4", "-p", "8888"},
      "MicroXRCEAgent"),
    "MicroXRCEAgent_8888");
  EXPECT_EQ(
    classifyProcessLabel({"gz", "sim", "-s", "-r", "world.sdf"}, "gz"),
    "gz_sim");
  EXPECT_EQ(
    classifyProcessLabel({"/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "launch", "agc_task"}, "python3"),
    "ros2_launch");

  const std::string raw = std::string("gz") + '\0' + "sim" + '\0' + "-s" + '\0';
  const auto parsed = parseProcCmdline(raw);
  ASSERT_EQ(parsed.size(), 3U);
  EXPECT_EQ(classifyProcessLabel(parsed, "gz"), "gz_sim");
}

TEST(ResourceMetrics, ParsesNvidiaSmiAndTimingJsonFields)
{
  const auto gpu = parseNvidiaSmiCsv(
    "NVIDIA GeForce RTX 4060 Laptop GPU, 32, 9, 995, 8188\n");
  ASSERT_TRUE(gpu.has_value());
  EXPECT_EQ(gpu->name, "NVIDIA GeForce RTX 4060 Laptop GPU");
  ASSERT_TRUE(gpu->util_gpu_pct.has_value());
  EXPECT_NEAR(*gpu->util_gpu_pct, 32.0, 1e-6);
  ASSERT_TRUE(gpu->mem_used_mb.has_value());
  EXPECT_NEAR(*gpu->mem_used_mb, 995.0, 1e-6);
  ASSERT_TRUE(gpu->mem_total_mb.has_value());
  EXPECT_NEAR(*gpu->mem_total_mb, 8188.0, 1e-6);

  const auto na_gpu = parseNvidiaSmiCsv("Test GPU, [N/A], 10, 500, 4096\n");
  ASSERT_TRUE(na_gpu.has_value());
  EXPECT_FALSE(na_gpu->util_gpu_pct.has_value());

  const std::string timing =
    "{\"frame_wall_ms\":14.25,\"budget_ms\":100.0,\"components\":18}";
  ASSERT_TRUE(parseJsonNumberField(timing, "frame_wall_ms").has_value());
  EXPECT_NEAR(*parseJsonNumberField(timing, "frame_wall_ms"), 14.25, 1e-6);
  EXPECT_FALSE(parseJsonNumberField(timing, "missing_key").has_value());
}

TEST(ResourceMetrics, AggregatesSeriesSortsNodesAndHandlesEmptyAsNull)
{
  ResourceMetricsCollector empty;
  const std::string empty_json = empty.json();
  EXPECT_NE(empty_json.find("\"samples\": 0"), std::string::npos);
  EXPECT_NE(empty_json.find("\"available\": false"), std::string::npos);
  EXPECT_NE(empty_json.find("\"headroom_pct_at_p95\": null"), std::string::npos);

  ResourceMetricsCollector col;
  col.setSamplePeriodS(1.0);
  col.setTargetPgid(4242);
  col.setCpuCores(16);
  col.recordHostSample(25.0, 4000.0, 16000.0);
  col.recordHostSample(35.0, 4200.0, 16000.0);
  col.recordProcessCpuSample({
    {"gz_sim", 120.0, 500.0},
    {"nadir_projection", 20.0, 100.0},
  });
  col.recordProcessCpuSample({
    {"gz_sim", 160.0, 550.0},
    {"nadir_projection", 30.0, 110.0},
  });
  col.recordGpuSample({"RTX 4060", 28.0, 8.0, 900.0, 8188.0});
  col.recordNadirTimingJson("{\"frame_wall_ms\":15.0,\"budget_ms\":100.0}");
  col.recordNadirTimingJson("{\"frame_wall_ms\":110.0,\"budget_ms\":100.0}");
  col.recordMapTimingJson("{\"rebuild_ms\":4.5,\"publish_ms\":1.2,\"total_ms\":5.7}");

  const std::string j = col.json();
  EXPECT_NE(j.find("\"definition_version\": \"resource_headroom_v1\""), std::string::npos);
  EXPECT_NE(j.find("\"samples\": 2"), std::string::npos);
  EXPECT_NE(j.find("\"available\": true"), std::string::npos);
  EXPECT_NE(j.find("\"name\": \"RTX 4060\""), std::string::npos);
  EXPECT_NE(j.find("\"frames\": 2"), std::string::npos);
  EXPECT_NE(j.find("\"over_budget_frames\": 1"), std::string::npos);
  EXPECT_NE(j.find("\"ticks\": 1"), std::string::npos);

  const size_t pos_gz = j.find("\"name\": \"gz_sim\"");
  const size_t pos_nadir = j.find("\"name\": \"nadir_projection\"");
  ASSERT_NE(pos_gz, std::string::npos);
  ASSERT_NE(pos_nadir, std::string::npos);
  EXPECT_LT(pos_gz, pos_nadir);
}
