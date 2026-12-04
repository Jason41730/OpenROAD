// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "gpl/Replace.h"
#include "point.h"

namespace odb {
class dbBlock;
class dbBTerm;
class dbITerm;
class dbNet;
}

namespace sta {
class dbNetwork;
}

namespace utl {
class Logger;
}

namespace gpl {

class GCell;
class GNet;
class NesterovBaseCommon;

class ClockAware
{
 public:
  ClockAware(const ClockAwareOptions& options,
             odb::dbBlock* block,
             sta::dbNetwork* network,
             const NesterovBaseCommon& nbc,
             utl::Logger* logger);

  void discoverClocks();
  bool applies(float overflow) const;
  bool drops(const GNet* net) const;
  bool hasDroppedNets() const { return !dropped_.empty(); }

  void beginIteration(int iteration, float overflow, FloatPoint wl_coeff);
  void endIteration(bool accept);
  void reportFinalLength();

  // Add a descent force and its diagonal preconditioner to RePlAce's terms.
  float addForce(const GCell* cell,
                 FloatPoint& force,
                 FloatPoint& preconditioner) const;

 private:
  struct ClockNet
  {
    odb::dbNet* net;
    odb::dbBTerm* port = nullptr;
    odb::dbITerm* driver = nullptr;
    std::vector<odb::dbITerm*> sinks;
  };

  struct SinkPath
  {
    uint32_t sink_id;
    FloatPoint parent;
    FloatPoint inherited_force;
    float leaf_weight;
    float sum_weight;
  };

  FloatPoint evaluate(const GCell* cell, const SinkPath& path) const;
  double buildTrees(float overflow, bool measure_only);

  ClockAwareOptions options_;
  odb::dbBlock* block_;
  sta::dbNetwork* network_;
  const NesterovBaseCommon& nbc_;
  utl::Logger* logger_;
  std::vector<ClockNet> clock_nets_;
  std::unordered_map<const GCell*, std::vector<SinkPath>> paths_;
  std::unordered_map<uint32_t, FloatPoint> history_;
  std::unordered_set<const GNet*> dropped_;
  FloatPoint wl_coeff_;
  double eta_ = 0;
};

}  // namespace gpl
