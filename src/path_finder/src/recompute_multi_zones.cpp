// Recomputes the conflict zones of a multi_robot_node result file from its saved paths, with the
// current conflict_zones.h, and writes a new file; the input is not changed.
//
//   recompute_multi_zones IN_RESULT.json OUT_RESULT.json [step]
//
// Every successful run with saved paths gets new zones, zone statistics and zone_time (measured
// here; the planner run's value is kept as zone_time_original). Runs made with shortcut also get
// their *_raw zone fields from path_raw. Saved points are rounded to 0.1 mm, so distances can
// differ from the planner run by about that much.
#include "path_finder/multi/conflict_zones.h"

#include <nlohmann/json.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>

using json = nlohmann::json;
using multi::Path2;

static void setZones(json &run, const std::vector<Path2> &paths, double D, double step, const std::string &suffix, bool with_list)
{
  auto t0 = std::chrono::steady_clock::now();
  std::vector<multi::ConflictZone> zones = multi::findConflictZones(paths, D, step);
  multi::ZoneStats st = multi::summarizeZones(zones, paths);
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  run["n_zones" + suffix] = st.n_zones;
  run["conflict_pairs" + suffix] = st.conflict_pairs;
  run["head_on_zones" + suffix] = st.head_on_zones;
  run["zone_length" + suffix] = st.zone_length;
  run["overlap_fraction" + suffix] = st.overlap_fraction;
  if (!with_list)
    return;
  if (!run.contains("zone_time_original") && run.contains("zone_time"))
    run["zone_time_original"] = run["zone_time"];
  run["zone_time"] = secs;
  run["endpoint_zones"] = st.endpoint_zones;
  run["same_dir_zones"] = st.same_dir_zones;
  json list = json::array();
  for (const auto &z : zones)
    list.push_back({{"a", z.a}, {"b", z.b}, {"a_in", z.a_in}, {"a_out", z.a_out}, {"b_in", z.b_in}, {"b_out", z.b_out}, {"min_dist", z.min_dist}, {"direction", z.direction}, {"start_a", z.start_a}, {"goal_a", z.goal_a}, {"start_b", z.start_b}, {"goal_b", z.goal_b}});
  run["zones"] = list;
}

static Path2 readPath(const json &pts)
{
  Path2 p;
  for (const auto &q : pts)
    p.emplace_back(q[0].get<double>(), q[1].get<double>());
  return p;
}

int main(int argc, char **argv)
{
  if (argc < 3)
  {
    std::fprintf(stderr, "usage: %s IN_RESULT.json OUT_RESULT.json [step]\n", argv[0]);
    return 2;
  }
  const double step = argc > 3 ? std::atof(argv[3]) : 0.1;
  json doc;
  {
    std::ifstream in(argv[1]);
    if (!in)
    {
      std::fprintf(stderr, "cannot read %s\n", argv[1]);
      return 2;
    }
    in >> doc;
  }
  const double D = doc.at("D").get<double>();
  long runs = 0, redone = 0, no_paths = 0, changed = 0, pairs_changed = 0;
  for (auto &run : doc.at("runs"))
  {
    ++runs;
    if (!run.at("success").get<bool>())
      continue;
    std::vector<Path2> paths, raws;
    bool all = true, raw = true;
    for (const auto &r : run.at("robots"))
    {
      if (!r.contains("path"))
      {
        all = false;
        break;
      }
      paths.push_back(readPath(r["path"]));
      if (r.contains("path_raw"))
        raws.push_back(readPath(r["path_raw"]));
      else
        raw = false;
    }
    if (!all)
    {
      ++no_paths;
      continue;
    }
    const int zones_before = run.value("n_zones", -1), pairs_before = run.value("conflict_pairs", -1);
    setZones(run, paths, D, step, "", true);
    if (raw && run.contains("n_zones_raw"))
      setZones(run, raws, D, step, "_raw", false);
    ++redone;
    changed += run["n_zones"].get<int>() != zones_before;
    pairs_changed += run["conflict_pairs"].get<int>() != pairs_before;
  }
  doc["zones_recomputed"] = {{"tool", "recompute_multi_zones"}, {"step", step}};
  const std::string tmp = std::string(argv[2]) + ".tmp";
  {
    std::ofstream out(tmp);
    out << doc.dump();
  }
  std::rename(tmp.c_str(), argv[2]);
  std::printf("%s: %ld runs, %ld recomputed, %ld without saved paths, %ld with another zone count, %ld with another pair count\n",
              argv[1], runs, redone, no_paths, changed, pairs_changed);
  return 0;
}
