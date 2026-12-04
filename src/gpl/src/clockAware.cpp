// SPDX-License-Identifier: BSD-3-Clause

#include "clockAware.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <utility>
#include <vector>

#include "db_sta/dbNetwork.hh"
#include "nesterovBase.h"
#include "odb/db.h"
#include "odb/geom.h"
#include "sta/Liberty.hh"
#include "utl/Logger.h"

namespace gpl {
namespace {

using utl::GPL;

FloatPoint point(int x, int y)
{
  return {static_cast<float>(x), static_cast<float>(y)};
}

FloatPoint center(const GCell* cell)
{
  return point(cell->dCx(), cell->dCy());
}

float waForce(float delta, float wl_coeff)
{
  // For two pins, WA is delta * tanh(delta / (2 * gamma)).
  // RePlAce adds the negative derivative to its descent direction.
  const float z = 0.5f * delta * wl_coeff;
  const float t = std::tanh(z);
  return -(t + z * (1 - t * t));
}

FloatPoint edgeForce(FloatPoint child, FloatPoint parent, FloatPoint coeff)
{
  return {waForce(child.x - parent.x, coeff.x),
          waForce(child.y - parent.y, coeff.y)};
}

struct Sink
{
  uint32_t id;
  const GCell* cell;
  FloatPoint location;
};

struct Node
{
  FloatPoint location;
  size_t parent;
  int depth;
  const Sink* sink = nullptr;
  FloatPoint edge_force;
};

// The root driver is at index zero. A preorder traversal emits each parent
// before its children, and every node's centroid is returned bottom up.
FloatPoint buildMmm(std::vector<Sink>::iterator first,
                    std::vector<Sink>::iterator last,
                    size_t parent,
                    bool split_x,
                    std::vector<Node>& nodes)
{
  const auto count = last - first;
  const size_t node = nodes.size();
  nodes.push_back({{}, parent, nodes[parent].depth + 1, nullptr, {}});
  if (count == 1) {
    nodes[node].sink = &*first;
    nodes[node].location = first->location;
    return first->location;
  }

  const auto mid = first + count / 2;
  std::nth_element(first, mid, last, [split_x](const Sink& a, const Sink& b) {
    const float av = split_x ? a.location.x : a.location.y;
    const float bv = split_x ? b.location.x : b.location.y;
    return av == bv ? a.id < b.id : av < bv;
  });
  const FloatPoint left = buildMmm(first, mid, node, !split_x, nodes);
  const FloatPoint right = buildMmm(mid, last, node, !split_x, nodes);
  const double fraction_left = double(mid - first) / count;
  nodes[node].location = {
      static_cast<float>(left.x * fraction_left + right.x * (1 - fraction_left)),
      static_cast<float>(left.y * fraction_left + right.y * (1 - fraction_left))};
  return nodes[node].location;
}

float layerWeight(int depth, int leaf_depth, double sigma, bool uniform)
{
  if (uniform) {
    return 1.0f;
  }
  const double layer = 3.0 * (1.0 - double(depth) / leaf_depth);
  constexpr double sqrt_two_pi = 2.5066282746310005;
  return std::exp(-0.5 * (layer / sigma) * (layer / sigma))
         / (sqrt_two_pi * sigma);
}

}  // namespace

ClockAware::ClockAware(const ClockAwareOptions& options,
                       odb::dbBlock* block,
                       sta::dbNetwork* network,
                       const NesterovBaseCommon& nbc,
                       utl::Logger* logger)
    : options_(options), block_(block), network_(network), nbc_(nbc), logger_(logger)
{
  discoverClocks();
}

void ClockAware::discoverClocks()
{
  clock_nets_.clear();
  history_.clear();
  size_t sink_count = 0;
  for (odb::dbNet* net : block_->getNets()) {
    if (net->getSigType().isSupply()) {
      continue;
    }
    ClockNet clock{net, nullptr, nullptr, {}};
    bool candidate = net->getSigType() == odb::dbSigType::CLOCK;
    bool gated = false;
    int drivers = 0;
    std::unordered_set<odb::dbInst*> unique_sinks;
    for (auto* term : net->getITerms()) {
      if (term->getIoType() == odb::dbIoType::OUTPUT) {
        ++drivers;
        clock.driver = term;
        continue;
      }
      if (term->getIoType() != odb::dbIoType::INPUT) {
        continue;
      }
      const auto* port = network_->libertyPort(network_->dbToSta(term));
      const bool clock_pin = term->getSigType() == odb::dbSigType::CLOCK
                             || (port && (port->isClock() || port->isClockGateClock()));
      if (!clock_pin) {
        continue;
      }
      candidate = true;
      auto* inst = term->getInst();
      const auto* liberty = network_->libertyCell(inst);
      if (liberty && liberty->isClockGate()) {
        gated = true;
      } else if ((liberty && liberty->hasSequentials())
                 || (!liberty && inst->getMaster()->isSequential())) {
        if (unique_sinks.insert(inst).second) {
          clock.sinks.push_back(term);
        }
      }
    }
    if (!candidate) {
      continue;
    }
    for (auto* term : net->getBTerms()) {
      if (term->getIoType() == odb::dbIoType::INPUT) {
        ++drivers;
        clock.port = term;
      }
    }
    if (clock.driver) {
      const auto* liberty = network_->libertyCell(clock.driver->getInst());
      gated |= liberty && liberty->isClockGate();
    }
    if (gated) {
      logger_->warn(GPL, 367, "Clock-aware placement skips gated clock {}.",
                    net->getName());
      continue;
    }
    if (clock.sinks.size() < 2) {
      continue;
    }
    if (drivers != 1) {
      logger_->warn(GPL, 368,
                    "Clock-aware placement skips {} with {} drivers.",
                    net->getName(), drivers);
      continue;
    }
    sink_count += clock.sinks.size();
    clock_nets_.push_back(std::move(clock));
  }
  logger_->info(GPL, 369, "Clock-aware placement found {} clock nets and {} sinks.",
                clock_nets_.size(), sink_count);
}

bool ClockAware::applies(float overflow) const
{
  return !clock_nets_.empty() && overflow < options_.start_overflow;
}

bool ClockAware::drops(const GNet* net) const
{
  return dropped_.count(net) != 0;
}

void ClockAware::beginIteration(int iteration,
                                float overflow,
                                FloatPoint wl_coeff)
{
  if (!applies(overflow)) {
    history_.clear();
    return;
  }
  wl_coeff_ = wl_coeff;
  // Eq. 5. Use a single exponent to avoid intermediate overflow.
  eta_ = std::exp(std::log(double(options_.k1))
                  + double(options_.k2) * (options_.k3 - double(overflow)));
  const double length = buildTrees(overflow, false);
  if (iteration % 10 == 0) {
    logger_->info(GPL, 370,
                  "Clock-aware iter {}: overflow={:.5f} eta={:.5g} Wc={:.3f} um",
                  iteration, overflow, eta_, block_->dbuToMicrons(length));
  }
}

double ClockAware::buildTrees(float overflow, bool measure_only)
{
  // Ge and Zhou Eq. 8 as printed. Overflow is nonnegative.
  const double sigma = 10.35 - std::exp(1.68 - overflow);
  double length = 0;
  for (const auto& clock : clock_nets_) {
    int x = 0;
    int y = 0;
    if (clock.port) {
      if (!clock.port->getFirstPinLocation(x, y)) {
        continue;
      }
    } else if (const auto* driver = nbc_.dbToNb(clock.driver)) {
      x = driver->cx();
      y = driver->cy();
    } else if (!clock.driver->getAvgXY(&x, &y)) {
      continue;
    }

    std::vector<Sink> sinks;
    sinks.reserve(clock.sinks.size());
    for (auto* term : clock.sinks) {
      auto* inst = term->getInst();
      const auto* cell = nbc_.dbToNb(inst);
      if (cell) {
        sinks.push_back({term->getId(), cell, center(cell)});
      } else if (inst->getPlacementStatus().isPlaced()) {
        const auto bbox = inst->getBBox()->getBox();
        sinks.push_back({term->getId(), nullptr, point(bbox.xCenter(), bbox.yCenter())});
      }
    }
    if (sinks.size() < 2) {
      continue;
    }

    std::vector<Node> nodes;
    nodes.reserve(2 * sinks.size());
    nodes.push_back({point(x, y), 0, 0, nullptr, {}});
    buildMmm(sinks.begin(), sinks.end(), 0, true, nodes);
    for (size_t index = 1; index < nodes.size(); ++index) {
      Node& node = nodes[index];
      const auto& parent = nodes[node.parent].location;
      length += std::abs(double(node.location.x) - parent.x)
                + std::abs(double(node.location.y) - parent.y);
      if (!measure_only && !node.sink) {
        node.edge_force = edgeForce(node.location, parent, wl_coeff_);
      }
    }
    if (measure_only) {
      continue;
    }

    // A balanced median tree has at most two adjacent leaf depths. Cache
    // weights per depth because Eq. 7 normalizes by each sink's path length.
    std::array<std::vector<float>, 2> weights;
    for (const Node& leaf : nodes) {
      if (!leaf.sink || !leaf.sink->cell || leaf.sink->cell->isLocked()) {
        continue;
      }
      auto& layer = weights[leaf.depth % 2];
      if (layer.empty()) {
        for (int i = 0; i <= leaf.depth; ++i) {
          layer.push_back(layerWeight(i, leaf.depth, sigma, options_.uniform));
        }
      }
      SinkPath path{leaf.sink->id, nodes[leaf.parent].location, {},
                    layer[leaf.depth], layer[leaf.depth]};
      for (size_t index = leaf.parent; index != 0; index = nodes[index].parent) {
        const Node& node = nodes[index];
        const float weight = layer[node.depth];
        path.inherited_force.x += weight * node.edge_force.x;
        path.inherited_force.y += weight * node.edge_force.y;
        path.sum_weight += weight;
      }
      paths_[leaf.sink->cell].push_back(path);
    }
    if (options_.drop_clock_net) {
      const auto* gnet = nbc_.dbToNb(clock.net);
      if (gnet && gnet->getPbNets().size() == 1) {
        dropped_.insert(gnet);
      }
    }
  }
  return length;
}

FloatPoint ClockAware::evaluate(const GCell* cell, const SinkPath& path) const
{
  const auto leaf_force = edgeForce(center(cell), path.parent, wl_coeff_);
  FloatPoint force{path.inherited_force.x + path.leaf_weight * leaf_force.x,
                   path.inherited_force.y + path.leaf_weight * leaf_force.y};
  if (const auto it = history_.find(path.sink_id); it != history_.end()) {
    force.x = options_.history * it->second.x + (1 - options_.history) * force.x;
    force.y = options_.history * it->second.y + (1 - options_.history) * force.y;
  }
  return force;
}

float ClockAware::addForce(const GCell* cell,
                           FloatPoint& force,
                           FloatPoint& preconditioner) const
{
  const auto it = paths_.find(cell);
  if (it == paths_.end() || cell->isLocked()) {
    return 0;
  }
  double clock_x = 0;
  double clock_y = 0;
  double path_weight = 0;
  for (const auto& path : it->second) {
    const auto raw = evaluate(cell, path);
    clock_x += raw.x;
    clock_y += raw.y;
    path_weight += path.sum_weight;
  }
  force.x += eta_ * clock_x;
  force.y += eta_ * clock_y;
  const double weight = 2 * eta_ * path_weight;
  preconditioner.x += weight;
  preconditioner.y += weight;
  return std::abs(clock_x) + std::abs(clock_y);
}

void ClockAware::endIteration(bool accept)
{
  if (accept && options_.history > 0) {
    std::unordered_map<uint32_t, FloatPoint> updated;
    for (const auto& [cell, paths] : paths_) {
      for (const auto& path : paths) {
        updated[path.sink_id] = evaluate(cell, path);
      }
    }
    history_.swap(updated);
  }
  paths_.clear();
  dropped_.clear();
}

void ClockAware::reportFinalLength()
{
  if (!clock_nets_.empty()) {
    logger_->info(GPL, 371, "Clock-aware final Wc={:.3f} um",
                  block_->dbuToMicrons(buildTrees(0, true)));
  }
}

}  // namespace gpl
