#include "Router.h"
#include <algorithm>

namespace Router {
#if DEBUG
size_t Node::_nodectr = 0;
#endif
#define NUM_POINTS 1000
// a run of at least this many coordinates packed tighter than one pitch counts
// as a dense cluster worth thinning; shorter runs are left alone
#define DENSE_CLUSTER 4

int Router::_precision = 1;

using namespace boost::polygon::operators;

Via::Via(const Via& via, const Geom::Point& p) : _l{via._l}, _u{via._u}, _c{via._c}
{
  _center = via._center.trans(p);
  _lb     = via._lb.trans(p);
  _ub     = via._ub.trans(p);
  _cut    = via._cut.trans(p);
  _bbox   = via._bbox.trans(p);
  for (auto& c : via._cuts) {
    _cuts.emplace_back(c.trans(p));
  }
}

void Via::addCuts(const Geom::Point& o, const int wx, const int wy, const int nrow, const int ncol, const int sx, const int sy)
{
  _cuts.clear();
  Geom::Rect r{o.x(), o.y(), o.x() + wx, o.y() + wy};
  if (nrow == 1 && ncol == 1) {
    _cut = r;
    _bbox.merge(_cut);
  } else {
    for (int i = 0; i < nrow; ++i) {
      for (int j = 0; j < ncol; ++j) {
        _cuts.push_back(r.trans(Geom::Point(i * (sx + wx), j * (sy + wy))));
        _cut.merge(_cuts.back());
        _bbox.merge(_cuts.back());
      }
    }
  }
}

std::string Via::str() const
{
  return "l: " + std::to_string(_l) + " u: " + std::to_string(_u) + " c: " + std::to_string(_c) +
    " center: " + _center.str() + " lb: " + _lb.str() + " ub: " + _ub.str() + " cut: " + _cut.str() +
    " bbox: " + _bbox.str();
}

void Via::addShapes(Geom::LayerRects& lr) const
{
  lr[_l].push_back(_lb);
  lr[_u].push_back(_ub);
  if (_cuts.empty()) {
    lr[_c].push_back(_cut);
  } else {
    for (auto& c : _cuts) {
      lr[_c].push_back(c);
    }
  }
}

CostFn::CostFn(const DRC::LayerInfo& lf)
{
  auto& layers = lf.layers();
  _layerHCost.resize(layers.size(), COST_MAX);
  _layerVCost.resize(layers.size(), COST_MAX);
  _bendCost.resize(layers.size(), 0);
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (layers[i]->isMetal()) {
      auto r = std::max(1, static_cast<int>(layers[i]->meanR()));
      if (static_cast<DRC::MetalLayer*>(layers[i])->isHorizontal()) {
        _layerHCost[i] = r;
      }
      if (static_cast<DRC::MetalLayer*>(layers[i])->isVertical()) {
        _layerVCost[i] = r;
      }
      {
        auto ml = static_cast<DRC::MetalLayer*>(layers[i]);
        _bendCost[i] = static_cast<CostType>(r) * (ml->width() + ml->space()) * BEND_PITCHES;
      }
      _topRoutingLayer = static_cast<int>(i);
    }
  }
  _layerPairCost.resize(_layerHCost.size(), std::vector<CostType>(_layerHCost.size(), NO_VIA_COST));
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (layers[i]->isVia()) {
      auto l = lf.getLayers(static_cast<DRC::ViaLayer*>(layers[i]));
      auto r = std::max(1, static_cast<int>(layers[i]->meanR()));
      if (l.first >= 0 && l.second >= 0) {
        _layerPairCost[l.first][l.second] = r;
        _layerPairCost[l.second][l.first] = r;
      }
    }
  }
  _baseLayerPairCost = _layerPairCost;
  _minMetalCost = COST_MAX;
  for (int i = 0; i <= _topRoutingLayer; ++i) {
    _minMetalCost = std::min(_minMetalCost, std::min(_layerHCost[i], _layerVCost[i]));
  }
  if (_minMetalCost >= COST_MAX) _minMetalCost = 1;
  for (int i = 0; i <= _topRoutingLayer; ++i) {
    COUT_AT(LogLevel::ELEMENT) << "layer : " << i << " cost : " << _layerHCost[i] << ' ' << _layerVCost[i] << '\n';
  }
  COUT_AT(LogLevel::ELEMENT) << "cheapest metal cost (used inside pin neighbourhoods) : " << _minMetalCost << '\n';
  for (int i = 0; i <= _topRoutingLayer; ++i) {
    if (i > 0) {
      COUT_AT(LogLevel::ELEMENT) << "layerPairCost : " << i << ' ' << i - 1 << ' ' << _layerPairCost[i][i-1] << '\n';
    }
    if (i < _topRoutingLayer) {
      COUT_AT(LogLevel::ELEMENT) << "layerPairCost : " << i << ' ' << i + 1 << ' ' << _layerPairCost[i][i+1] << '\n';
    }
  }
}

CostType CostFn::deltaCost(const Node& n1, const Node& n2) const
{
  CostType dc{0};

  if (n1.z() == n2.z()) {
    CostType bendCost{0};
    if (n1.parent() == &n2 && n2.parent() && n2.parent()->z() == n2.z()) {
      if ((n1.x() == n2.x() && n2.parent()->x() != n1.x())
          || (n1.y() == n2.y() && n2.parent()->y() != n1.y())){
        bendCost = _bendCost[n1.z()];
        /*COUT << "bend cost : " << bendCost << ' ' << std::min(_layerVCost[n1.z()], _layerHCost[n1.z()]) << '\n' ;
        n1.print("bend1 : ");
        n2.print("bend2 : ");
        n2.parent()->print("bend3 : ");*/
      }
    }
    if (n1.x() == n2.x() && _layerVCost[n1.z()] < COST_MAX) {
      const CostType c = relaxed(_layerVCost[n1.z()], n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
      return (bendCost + c * std::abs(n1.y() - n2.y()));
    }
    if (n1.y() == n2.y() && _layerHCost[n1.z()] < COST_MAX) {
      const CostType c = relaxed(_layerHCost[n1.z()], n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
      return (bendCost + c * std::abs(n1.x() - n2.x()));
    }
  }
  if (n1.x() == n2.x() && n1.y() == n2.y()) {
    if (abs(n2.z() - n1.z()) == 1) {
      return _layerPairCost[n1.z()][n2.z()];
    }
  }
  const int dx = std::abs(n1.x() - n2.x());
  const int dy = std::abs(n1.y() - n2.y());
  auto minz = std::min(n1.z(), n2.z());
  auto maxz = std::max(n1.z(), n2.z());
  CostType minHCost(COST_MAX), minVCost(COST_MAX);
  auto window = [&]() {
    minHCost = COST_MAX;
    minVCost = COST_MAX;
    for (int i = minz; i <= maxz; ++i) {
      minHCost = std::min(minHCost, _layerHCost[i]);
      minVCost = std::min(minVCost, _layerVCost[i]);
    }
  };
  if (_layerHCost[minz] != _layerVCost[minz]) {
    if (minz < _topRoutingLayer) maxz = minz + 1;
    else minz -= 1;
  }
  window();
  if (dx > 0 && minHCost >= COST_MAX) minHCost = _minMetalCost;
  if (dy > 0 && minVCost >= COST_MAX) minVCost = _minMetalCost;
  if (n1.z() == n2.z()) {
    minHCost = relaxed(minHCost, n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
    minVCost = relaxed(minVCost, n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
  }
  dc += (minHCost * dx) + (minVCost * dy);
  if (dx && dy) {
    for (int i = minz; i <= maxz; ++i) {
      if (_layerHCost[i] == minHCost && minHCost == minVCost && _layerVCost[i] == _layerHCost[i]) {
        dc += (i < _topRoutingLayer) ? _layerPairCost[i][i + 1] / 2 : _layerPairCost[i][i - 1] / 2;
        break;
      }
    }
  }
  for (int i = std::min(n1.z(), minz); i < std::max(n1.z(), minz); ++i) {
    dc += _layerPairCost[i][i+1];
  }
  for (int i = minz; i < maxz; ++i) {
    dc += _layerPairCost[i][i+1];
  }
  for (int i = std::min(n2.z(), maxz); i < std::max(n2.z(), maxz); ++i) {
    dc += _layerPairCost[i][i+1];
  }
  /*
  {
    std::set<int> minHCostLayers, minVCostLayers;
    for (int i = 0; i <= _topRoutingLayer; ++i) {
      if (_layerHCost[i] == minHCost) minHCostLayers.insert(i);
      if (_layerVCost[i] == minVCost) minVCostLayers.insert(i);
    }
    for (int i = 0; i <= _topRoutingLayer; ++i) {
      minHCost = std::min(minHCost, _layerHCost[i]);
      minVCost = std::min(minVCost, _layerVCost[i]);
    }
    auto hit{std::lower_bound(minHCostLayers.begin(), minHCostLayers.end(), minz - 1)};
    auto vit{std::lower_bound(minVCostLayers.begin(), minVCostLayers.end(), minz - 1)};
    bool hinbetween{hit != minHCostLayers.end() && *hit <= maxz};
    bool vinbetween{vit != minVCostLayers.end() && *vit <= maxz};
    dc += (minHCost * std::abs(n1.x() - n2.x())) + (minVCost * std::abs(n1.y() - n2.y()));
    //case : minz <= minHCostLayers, minVCostLayers <= maxz
    for (int i = minz; i < maxz; ++i) {
      dc += _layerPairCost[i][i+1];
    }
    if (hinbetween && !vinbetween) {
      if (!minVCostLayers.empty()) {
        if (*minVCostLayers.rbegin() < minz) {
          for (int i = *minVCostLayers.rbegin(); i < minz; ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        } else if (*minVCostLayers.begin() > maxz) {
          for (int i = maxz; i < *minVCostLayers.begin(); ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        }
      }
    } else if (!hinbetween && vinbetween) {
      if (!minHCostLayers.empty()) {
        if (*minHCostLayers.rbegin() < minz) {
          for (int i = *minHCostLayers.rbegin(); i < minz; ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        } else if (*minHCostLayers.begin() > maxz) {
          for (int i = maxz; i < *minHCostLayers.begin(); ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        }
      }
    } else if (!hinbetween && !vinbetween) {
      if (!minHCostLayers.empty() && !minVCostLayers.empty()) {
        if (*minVCostLayers.rbegin() < minz && *minHCostLayers.rbegin() < minz) {
          for (int i = std::min(*minVCostLayers.rbegin(), *minHCostLayers.rbegin()); i < minz; ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        } else if (*minVCostLayers.rbegin() < minz && *minHCostLayers.begin() > maxz) {
          for (int i = *minVCostLayers.rbegin(); i < minz; ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
          for (int i = maxz; i < *minHCostLayers.begin(); ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        } else if (*minHCostLayers.rbegin() < minz && *minVCostLayers.begin() > maxz) {
          for (int i = *minHCostLayers.rbegin(); i < minz; ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
          for (int i = maxz; i < *minVCostLayers.begin(); ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        } else if (*minHCostLayers.begin() > maxz && *minVCostLayers.begin() > maxz) {
          for (int i = maxz; i < std::max(*minHCostLayers.begin(), *minVCostLayers.begin()); ++i) {
            dc += 2 * _layerPairCost[i][i+1];
          }
        }
      }
    }
  }*/

  return dc;
}

// lower bound that never exceeds a route cost: min rates + via stack
CostType CostFn::admissibleBound(const Node& n1, const Node& n2) const
{
  const int dx = std::abs(n1.x() - n2.x());
  const int dy = std::abs(n1.y() - n2.y());
  CostType minH = COST_MAX, minV = COST_MAX;
  for (int i = 0; i <= _topRoutingLayer; ++i) {
    minH = std::min(minH, _layerHCost[i]);
    minV = std::min(minV, _layerVCost[i]);
  }
  if (minH >= COST_MAX) minH = _minMetalCost;
  if (minV >= COST_MAX) minV = _minMetalCost;
  CostType dc = minH * dx + minV * dy;
  const int lo = std::min(n1.z(), n2.z()), hi = std::max(n1.z(), n2.z());
  for (int i = lo; i < hi; ++i) dc += _layerPairCost[i][i + 1];
  if (dx && dy && lo == hi && (_layerHCost[lo] >= COST_MAX || _layerVCost[lo] >= COST_MAX)) {
    // both directions needed on a layer that forbids one: a layer change is forced
    CostType v = CostTypeMax;
    if (lo < _topRoutingLayer) v = std::min(v, _layerPairCost[lo][lo + 1]);
    if (lo > 0) v = std::min(v, _layerPairCost[lo][lo - 1]);
    if (v < CostTypeMax) dc += v;
  }
  return dc;
}

// deltaCost with a layer window that widens past one adjacent layer; ranks patternRoute() pairs only
CostType CostFn::patternLowerBound(const Node& n1, const Node& n2) const
{
  CostType dc{0};

  if (n1.z() == n2.z()) {
    CostType bendCost{0};
    if (n1.parent() == &n2 && n2.parent() && n2.parent()->z() == n2.z()) {
      if ((n1.x() == n2.x() && n2.parent()->x() != n1.x())
          || (n1.y() == n2.y() && n2.parent()->y() != n1.y())){
        bendCost = _bendCost[n1.z()];
      }
    }
    if (n1.x() == n2.x() && _layerVCost[n1.z()] < COST_MAX) {
      const CostType c = relaxed(_layerVCost[n1.z()], n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
      return (bendCost + c * std::abs(n1.y() - n2.y()));
    }
    if (n1.y() == n2.y() && _layerHCost[n1.z()] < COST_MAX) {
      const CostType c = relaxed(_layerHCost[n1.z()], n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
      return (bendCost + c * std::abs(n1.x() - n2.x()));
    }
  }
  if (n1.x() == n2.x() && n1.y() == n2.y()) {
    if (abs(n2.z() - n1.z()) == 1) {
      return _layerPairCost[n1.z()][n2.z()];
    }
  }
  const int dx = std::abs(n1.x() - n2.x());
  const int dy = std::abs(n1.y() - n2.y());
  const int minz0 = std::min(n1.z(), n2.z());
  const int maxz0 = std::max(n1.z(), n2.z());
  if (_widenedWindowDirty) buildWidenedWindowCache();
  const auto& widened = _widenedWindowCache[minz0][maxz0];
  int minz = widened.first, maxz = widened.second;
  CostType minHCost(COST_MAX), minVCost(COST_MAX);
  auto window = [&]() {
    minHCost = COST_MAX;
    minVCost = COST_MAX;
    for (int i = minz; i <= maxz; ++i) {
      minHCost = std::min(minHCost, _layerHCost[i]);
      minVCost = std::min(minVCost, _layerVCost[i]);
    }
  };
  window();
  if (dx > 0 && minHCost >= COST_MAX) minHCost = _minMetalCost;
  if (dy > 0 && minVCost >= COST_MAX) minVCost = _minMetalCost;
  if (n1.z() == n2.z()) {
    minHCost = relaxed(minHCost, n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
    minVCost = relaxed(minVCost, n1.z(), n1.x(), n1.y(), n2.x(), n2.y());
  }
  dc += (minHCost * dx) + (minVCost * dy);
  if (dx && dy) {
    for (int i = minz; i <= maxz; ++i) {
      if (_layerHCost[i] == minHCost && minHCost == minVCost && _layerVCost[i] == _layerHCost[i]) {
        dc += (i < _topRoutingLayer) ? _layerPairCost[i][i + 1] / 2 : _layerPairCost[i][i - 1] / 2;
        break;
      }
    }
  }
  for (int i = std::min(n1.z(), minz); i < std::max(n1.z(), minz); ++i) {
    dc += _layerPairCost[i][i+1];
  }
  for (int i = minz; i < maxz; ++i) {
    dc += _layerPairCost[i][i+1];
  }
  for (int i = std::min(n2.z(), maxz); i < std::max(n2.z(), maxz); ++i) {
    dc += _layerPairCost[i][i+1];
  }
  return dc;
}

void CostFn::updatendr(const std::map<int, DRC::Direction>& ndrdir, const std::set<int>& preflayers)
{
  _widenedWindowDirty = true;
  _savedLayerHCost = _layerHCost;
  _savedLayerVCost = _layerVCost;
  _preflayers = preflayers;
  for (auto& it : ndrdir) {
    auto mincost{std::min(_layerHCost[it.first], _layerVCost[it.first])};
    if (it.second == DRC::Direction::ORTHOGONAL) {
      _layerVCost[it.first] = mincost;
      _layerHCost[it.first] = mincost;
    } else if (it.second == DRC::Direction::VERTICAL) {
      _layerHCost[it.first] = COST_MAX;
      _layerVCost[it.first] = mincost;
    } else if (it.second == DRC::Direction::HORIZONTAL) {
      _layerVCost[it.first] = COST_MAX;
      _layerHCost[it.first] = mincost;
    }
    COUT_AT(LogLevel::ELEMENT) << "ndr dir : " << it.first << ' ' << _layerVCost[it.first] << ' ' << _layerHCost[it.first] << '\n';
  }
  if (!preflayers.empty()) {
    // The listed layers keep the layer table's costs. The others stay open, for a net the listed ones cannot
    // route, at a cost far above any of them; a direction that is closed stays closed.
    CostType top = 1;
    for (int i : preflayers) {
      if (i < 0 || i > _topRoutingLayer) continue;
      for (const CostType c : {_layerHCost[i], _layerVCost[i]})
        if (c < COST_MAX) top = std::max(top, c);
    }
    const CostType high = std::min<CostType>(top * UNLISTED_LAYER_COST, COST_MAX / 2);
    for (int i = 0; i <= _topRoutingLayer; ++i) {
      if (preflayers.count(i)) continue;
      if (_layerHCost[i] < COST_MAX) _layerHCost[i] = high;
      if (_layerVCost[i] < COST_MAX) _layerVCost[i] = high;
    }
  }
  if (!preflayers.empty() || !ndrdir.empty()) {
    for (int i = 0; i <= _topRoutingLayer; ++i) {
      COUT_AT(LogLevel::ELEMENT) << "layer cost (" << i << ") : " << _layerHCost[i] << ' ' << _layerVCost[i] << '\n';
    }
  }
}

// -viacost: a via costs at least `pitches` wire pitches of the cheaper metal it joins
void CostFn::setViaPitches(const double pitches, const DRC::LayerInfo& lf)
{
  auto& layers = lf.layers();
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (!layers[i]->isVia()) continue;
    auto l = lf.getLayers(static_cast<DRC::ViaLayer*>(layers[i]));
    if (l.first < 0 || l.second < 0) continue;
    const int lo = std::min(l.first, l.second);
    auto ml = static_cast<DRC::MetalLayer*>(layers[lo]);
    CostType r = COST_MAX;
    for (int z : {l.first, l.second}) r = std::min(r, std::min(_layerHCost[z], _layerVCost[z]));
    if (r >= COST_MAX) continue;
    const CostType c = std::max(_baseLayerPairCost[l.first][l.second], pitches * r * (ml->width() + ml->space()));
    _layerPairCost[l.first][l.second] = _layerPairCost[l.second][l.first] = c;
    _baseLayerPairCost[l.first][l.second] = _baseLayerPairCost[l.second][l.first] = c;
  }
  markCostTablesDirty();
}

// UnitR is sheet resistance in mOhm/sq and a wire costs UnitR per unit length, so one ohm of width-W metal costs
// 1000 W: a via of R ohms is priced as that much of the narrower metal it joins
void CostFn::setViaFromResistance(const DRC::LayerInfo& lf)
{
  auto& layers = lf.layers();
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (!layers[i]->isVia()) continue;
    auto l = lf.getLayers(static_cast<DRC::ViaLayer*>(layers[i]));
    if (l.first < 0 || l.second < 0) continue;
    const int w = std::min(static_cast<DRC::MetalLayer*>(layers[l.first])->width(),
                           static_cast<DRC::MetalLayer*>(layers[l.second])->width());
    const CostType c = std::max(_baseLayerPairCost[l.first][l.second], 1000. * layers[i]->meanR() * w);
    _layerPairCost[l.first][l.second] = _layerPairCost[l.second][l.first] = c;
    _baseLayerPairCost[l.first][l.second] = _baseLayerPairCost[l.second][l.first] = c;
    const CostType m = std::min(std::min(_layerHCost[l.first], _layerVCost[l.first]),
                                std::min(_layerHCost[l.second], _layerVCost[l.second]));
    COUT_AT(LogLevel::ELEMENT) << "via " << layers[i]->name() << " : " << layers[i]->meanR() << " ohm, cost " << c
         << (m < COST_MAX ? " = " + std::to_string(static_cast<long long>(c / m)) + " of the cheaper metal" : "") << '\n';
  }
  markCostTablesDirty();
}

Router::Router(const DRC::LayerInfo& lf) : _cf{lf}, _sol{nullptr}, _minLayer{INT_MAX}, _maxLayer{0}, _maxRoutingLayer{0}, _name{}, _lf{lf}
{
  auto& layers = lf.layers();
  _widthx.reserve(layers.size());
  _widthy.reserve(layers.size());
  _spacex.reserve(layers.size());
  _spacey.reserve(layers.size());
  _ndrwidthx.reserve(layers.size());
  _ndrwidthy.reserve(layers.size());
  _ndrspacex.reserve(layers.size());
  _ndrspacey.reserve(layers.size());
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (layers[i]->isMetal()) {
      auto mlayer = static_cast<DRC::MetalLayer*>(layers[i]);
      _widthx.push_back(mlayer->width());
      _widthy.push_back(mlayer->width());
      // MinSpacing below the pitch's spacing is the real rule: route to it.
      // Packing at pitch - width instead (sky130 met2 0.46 - 0.14 = 0.32 um,
      // the rule 0.14) ruled out every legal via1 beside a narrow FET's met2
      // S/D bars and sent an inverter's input round the cell. Above it, keep
      // routing at the pitch's spacing and warn (below).
      const int routeSpace = (mlayer->minSpace() > 0 && mlayer->minSpace() < mlayer->space())
                                 ? mlayer->minSpace() : mlayer->space();
      _spacex.push_back(routeSpace);
      _spacey.push_back(routeSpace);
      const int drcs = (mlayer->minSpace() > 0 && mlayer->minSpace() < mlayer->space())
                           ? mlayer->minSpace() : std::max(mlayer->space(), mlayer->minSpace());
      _drcspacex.push_back(drcs);
      _drcspacey.push_back(drcs);
      if (mlayer->minSpace() > mlayer->space()) {
        CERR << "WARNING: layer " << mlayer->name() << " pitch gives spacing "
             << mlayer->space() << " but MinSpacing is " << mlayer->minSpace()
             << "; routing will pack to " << mlayer->space()
             << " and the final DRC check will flag it (pitch should be >= "
             << (mlayer->width() + mlayer->minSpace()) << ")\n";
      }
      _minarea.push_back(mlayer->minArea());
      if (verboseAt(LogLevel::ELEMENT)) {
        if (mlayer->unitC() > 0) COUT << "layer capacitance : " << mlayer->name() << ' ' << mlayer->unitC() << " aF/um\n";
        COUT << "layer : " << i << " width : " << _widthx.back() << " space : " << _spacex.back() << " v : " << _cf.isVert(i) << " h : " << _cf.isHor(i);
        if (_minarea.back() > 0) COUT << " minArea : " << _minarea.back();
        COUT << '\n';
      }
    }
  }
  _aboveViaLayer.resize(_widthx.size(), -1);
  _belowViaLayer.resize(_widthx.size(), -1);
  _ndrwidthx.resize(_widthx.size(), INT_MAX);
  _ndrwidthy.resize(_widthy.size(), INT_MAX);
  _ndrspacex.resize(_spacex.size(), INT_MAX);
  _ndrspacey.resize(_spacey.size(), INT_MAX);
  for (unsigned i = 0; i < layers.size(); ++i) {
    if (layers[i]->isVia()) {
      auto vlayer = static_cast<DRC::ViaLayer*>(layers[i]);
      auto l = lf.getLayers(vlayer);
      if (l.first >= 0) _aboveViaLayer[l.first]  = i;
      if (l.second >= 0) _belowViaLayer[l.second] = i;
      _widthx.push_back(vlayer->widthx());
      _widthy.push_back(vlayer->widthy());
      _minarea.push_back(0);
      _spacex.push_back(vlayer->spacex());
      _spacey.push_back(vlayer->spacey());
      _drcspacex.push_back(vlayer->spacex());
      _drcspacey.push_back(vlayer->spacey());
    }
  }
  for (unsigned i = 0; i < _aboveViaLayer.size(); ++i) {
      COUT_AT(LogLevel::ELEMENT) << "layer : " << i << " above : " << _aboveViaLayer[i] << " below : " << _belowViaLayer[i] << '\n';
  }
  _minLayer = lf.signalBottomLayer();
  _maxLayer = lf.signalTopLayer();
  {
    CostType floorc = COST_MAX;
    for (int z = _minLayer; z <= _maxLayer; ++z) {
      floorc = std::min(floorc, std::min(_cf.hcost(z), _cf.vcost(z)));
    }
    _cf.setRelaxFloor(floorc);
    COUT_AT(LogLevel::ELEMENT) << "pin-neighbourhood relaxed cost floor : " << floorc << '\n';
  }
  _maxRoutingLayer = static_cast<int>(_widthx.size()) - 1;
  COUT_AT(LogLevel::ELEMENT) << "min routing layer : " << LAYER_NAMES[_minLayer] << " max routing layer : " << LAYER_NAMES[_maxLayer] << '\n';
  _nodes.resizeLayers(_maxLayer + 1);
  constructVias();
}

void Router::setGuide(const Geom::LayerRects& g, const CostType weight, const int pitch)
{
  _guidePitch = pitch;
  _guide = g;
  _guideByLayer.clear();
  _guideAll.clear();
  for (auto& l : _guide) {
    auto& v = _guideByLayer[l.first];
    for (auto& r : l.second) {
      v.push_back(r);
      _guideAll.push_back(r);
    }
  }
  _guideWeight = weight;
  _hasGuide = (weight > 0 && !_guideAll.empty());
}

double Router::unitC(const int z) const
{
  auto& layers = _lf.layers();
  if (z < 0 || z >= static_cast<int>(layers.size()) || !layers[z]->isMetal()) return 0;
  return static_cast<const DRC::MetalLayer*>(layers[z])->unitC();
}

CostType Router::baseRate(const int z) const
{
  auto& layers = _lf.layers();
  if (z < 0 || z >= static_cast<int>(layers.size()) || !layers[z]->isMetal()) return baseUnitCost();
  return std::max(1, static_cast<int>(layers[z]->meanR()));
}

CostType Router::baseUnitCost() const
{
  CostType m = CostTypeMax;
  for (int i = 0; i <= _cf.topRoutingLayer(); ++i) {
    m = std::min(m, std::min(_cf.hcost(i), _cf.vcost(i)));
  }
  return (m == CostTypeMax || m <= 0) ? 1 : m;
}

CostType Router::guideDeviation(const int x, const int y, const int z) const
{
  // Manhattan distance from (x,y) to the nearest rect in 'rs' (0 if inside one).
  auto nearest = [&](const Geom::Rects& rs) -> long {
    long best = -1;
    for (auto& r : rs) {
      long dx = std::max(std::max(r.xmin() - x, x - r.xmax()), 0);
      long dy = std::max(std::max(r.ymin() - y, y - r.ymax()), 0);
      long d = dx + dy;
      if (best < 0 || d < best) best = d;
      if (best == 0) break;
    }
    return best;
  };
  auto it = _guideByLayer.find(z);
  if (it != _guideByLayer.end() && !it->second.empty()) {
    long d = nearest(it->second);
    if (d >= 0) return static_cast<CostType>(d);
  }
  // no guide on this layer: the planar distance, plus a pitch per layer to the nearest layer the guide uses
  long d = nearest(_guideAll);
  int dz = INT_MAX;
  if (_guideLayers) for (auto& l : _guideByLayer) {
    if (!l.second.empty()) dz = std::min(dz, std::abs(l.first - z));
  }
  const long pitch = std::max(widthx(z), widthy(z)) + std::max(spacex(z), spacey(z));
  return d < 0 ? 0 : static_cast<CostType>(d + (dz == INT_MAX ? 0 : dz * pitch));
}

// createNode for a point met in a walk along a grid line (see NodeStore::step)
Node* Router::createNodeOn(NodeStore::Cursor& c, const int x, const int y, const int z, const Node* parent)
{
  Node** sl = _nodes.step(c, c.horiz ? x : y);
  if (!sl) return createNode(x, y, z, parent);
  if (!*sl) {
    *sl = allocNode(x, y, z, -1, -1, parent, 0);
    _nodes.notePut();
  }
  return *sl;
}

Node* Router::createNode(const int x, const int y, const int z,
    const Node* parent, const int fcost, const int tcost, const int pen)
{
  if (z < _minLayer || z > _maxLayer) COUT << "ERROR in layer no : " << z << '\n';
  Node** sl = _nodes.slot(x, y, z);
  Node* n = sl ? *sl : _nodes.get(x, y, z);
  if (!n) {
    n = allocNode(x, y, z, fcost, tcost, parent, pen);
    if (sl) { *sl = n; _nodes.notePut(); }
    else _nodes.putOffGrid(x, y, z, n);
#if DEBUG
    _nodeset.insert(n);
    COUT << "creating new node : " << x << ',' << y << ',' << z << '\n';
#endif
  }
  return n;
}

Geom::PointWidthSet Router::findValidPoints(const Geom::Rect& r, const int z, const Direction dir) const
{
  auto vert = _cf.isVert(z);
  auto hor = _cf.isHor(z);
  auto x = roundup(r.xcenter()), y = roundup(r.ycenter()); 
  Geom::PointWidthSet points;
  if (verboseAt(LogLevel::ELEMENT)) COUT << _name << " points : \n";
  //COUT << "x : " << x << " y : " << y << "\n";

  if (dir == DOWN || dir == UP) {
    auto adj = z;
    if (dir == UP) {
      if (z < _maxLayer) adj = z + 1;
    } else {
      if (z > _minLayer) adj = z - 1;
    }

    if (adj != z) {
      auto wx = widthx(adj), wy = widthy(adj);
      Geom::Rect padbox, zpadbox;
      if (dir == UP && !_upVias[z].empty()) {
        padbox = _upVias[z][0]->upad();
        zpadbox = _upVias[z][0]->lpad();
      }
      if (dir == DOWN && !_dnVias[z].empty()) {
        padbox = _dnVias[z][0]->lpad();
        zpadbox = _dnVias[z][0]->upad();
      }
      if (vert) {
        int space = roundup(std::max(spacey(adj) + ((wy % 2 == 0) ? wy/2 : (wy/2 + 1)), r.height()/NUM_POINTS));
        if (padbox.valid()) {
          space = std::max(space, padbox.width());
        }
        points.insert(std::make_pair(Geom::Point(x,y), widthy(z)));
        auto dimy{std::max(zpadbox.height(), widthy(z))/2};
        int yn = r.ymax() - dimy;
        while (yn >= (r.ymin() + dimy)) {
          points.insert(std::make_pair(Geom::Point(x,yn), widthy(z)));
          if (verboseAt(LogLevel::ELEMENT)) COUT << "pointv : " << x << ',' << yn << ',' << widthy(z) << '\n';
          yn -= space;
        }
      }
      if (hor) {
        int space = roundup(std::max(spacex(adj) + ((wx % 2 == 0) ? wx/2 : (wx/2 + 1)), r.width()/NUM_POINTS));
        if (padbox.valid()) {
          space = std::max(space, padbox.height());
        }
        points.insert(std::make_pair(Geom::Point(x,y), widthx(z)));
        auto dimx{std::max(zpadbox.width(), widthx(z))/2};
        int xn = r.xmax() - dimx;
        while (xn >= (r.xmin() + dimx)) {
          points.insert(std::make_pair(Geom::Point(xn,y), widthx(z)));
          if (verboseAt(LogLevel::ELEMENT)) COUT << "pointh : " << xn << ',' << y << ',' << widthx(z) << '\n';
          xn -= space;
        }
      }
    }
  } else if (dir == EAST || dir == WEST) {
    if (hor) {
      auto width = widthx(z);
#if DEBUG
      COUT << "we : " << width << '\n';
#endif
      if (!_cornerEscape) {
        int space = std::max(1, roundup(std::max(spacex(z) + ((width % 2 == 0) ? width/2 : (width/2 + 1)), r.width()/NUM_POINTS)));
        int lo = r.xmin() + width/2, hi = r.xmax() - width/2;
        if (hi < lo) {
          points.insert(std::make_pair(Geom::Point(x, y), width));
        } else {
          for (int xn = x; xn <= hi; xn += space)
            points.insert(std::make_pair(Geom::Point(xn, y), width));
          for (int xn = x - space; xn >= lo; xn -= space)
            points.insert(std::make_pair(Geom::Point(xn, y), width));
        }
      }
      // Corner/edge escape points: always used in the design-wide corner-escape
      // pass, and ALSO added here -- on top of whatever the centre track just
      // produced -- when that left very few candidates. A pin with only 1-2
      // centre-track points is often structurally blocked there regardless of
      // net order, so retrying it through the (powerless) reorder loop and then
      // waiting for a full second design pass is pure waste; offering the
      // corner points immediately lets the first attempt succeed instead.
      if (_cornerEscape || points.size() <= MIN_ESCAPE_POINTS) {
        const int fxlo = r.xmin() + width/2, fxhi = r.xmax() - width/2;
        const bool fitx = (fxhi >= fxlo);
        const bool cx = centreEscapeOnly(r.width(), width);
        const int bxlo = (cx || !fitx) ? roundup(r.xcenter()) : roundup(fxlo);
        const int bxhi = (cx || !fitx) ? roundup(r.xcenter()) : roundup(fxhi);
        if (width < r.height()) {
          int space = roundup(std::max(spacex(z) + ((width % 2 == 0) ? width/2 : (width/2 + 1)), r.height()/NUM_POINTS));
          for (auto right : {true, false}) {
            int ex = (right ? bxhi : bxlo);
            int yn = y;
            while (yn < r.ymax()) { points.insert(std::make_pair(Geom::Point(ex,yn), width)); yn += space; }
            yn = roundup(r.ycenter());
            while (yn <= (r.ymax() - width/2)) { points.insert(std::make_pair(Geom::Point(ex,yn), width)); yn += space; }
            yn = roundup(r.ycenter());
            while (yn >= (r.ymin() + width/2)) { points.insert(std::make_pair(Geom::Point(ex,yn), width)); yn -= space; }
          }
          int yn = roundup(r.ycenter());
          while (yn <= (r.ymax() - width/2)) {
            points.insert(std::make_pair(Geom::Point(bxlo,yn), width));
            points.insert(std::make_pair(Geom::Point(bxhi,yn), width));
            yn += space;
          }
          yn = roundup(r.ycenter());
          while (yn >= (r.ymin() + width/2)) {
            points.insert(std::make_pair(Geom::Point(bxlo,yn), width));
            points.insert(std::make_pair(Geom::Point(bxhi,yn), width));
            yn -= space;
          }
        }
        if (width != r.width()) {
          // rounded like every other access point: a pin whose width is an odd
          // multiple of the grid has its centre half a grid step off it
          points.insert(std::make_pair(Geom::Point(bxlo,roundup(r.ycenter())), width));
          points.insert(std::make_pair(Geom::Point(bxhi,roundup(r.ycenter())), width));
        }
      }
    }
  } else if (dir == NORTH || dir == SOUTH) {
    if (vert) {
      auto width = widthy(z);
#if DEBUG
      COUT << "wn : " << width << '\n';
#endif
      if (!_cornerEscape) {
        int space = std::max(1, roundup(std::max(spacey(z) + ((width % 2 == 0) ? width/2 : (width/2 + 1)), r.height()/NUM_POINTS)));
        int lo = r.ymin() + width/2, hi = r.ymax() - width/2;
        if (hi < lo) {
          points.insert(std::make_pair(Geom::Point(x, y), width));
        } else {
          for (int yn = y; yn <= hi; yn += space)
            points.insert(std::make_pair(Geom::Point(x, yn), width));
          for (int yn = y - space; yn >= lo; yn -= space)
            points.insert(std::make_pair(Geom::Point(x, yn), width));
        }
      }
      // Corner/edge escape points: always used in the design-wide corner-escape
      // pass, and ALSO added here when the centre track left very few
      // candidates (see the EAST/WEST branch above for the rationale).
      if (_cornerEscape || points.size() <= MIN_ESCAPE_POINTS) {
        // See the EAST/WEST branch: pull the edge candidates in by half a width so
        // the escape is flush with the pin rather than hanging outside it.
        const int fylo = r.ymin() + width/2, fyhi = r.ymax() - width/2;
        const bool fity = (fyhi >= fylo);
        const bool cy = centreEscapeOnly(r.height(), width);
        const int bylo = (cy || !fity) ? roundup(r.ycenter()) : roundup(fylo);
        const int byhi = (cy || !fity) ? roundup(r.ycenter()) : roundup(fyhi);
        if (width < r.width()) {
          int space = roundup(std::max(spacey(z) + ((width % 2 == 0) ? width/2 : (width/2 + 1)), r.width() / NUM_POINTS));
          int xn = roundup(r.xcenter());
          while (xn <= (r.xmax() - width/2)) {
            points.insert(std::make_pair(Geom::Point(xn,bylo), width));
            points.insert(std::make_pair(Geom::Point(xn,byhi), width));
            xn += space;
          }
          xn = roundup(r.xcenter());
          while (xn >= (r.xmin() + width/2)) {
            points.insert(std::make_pair(Geom::Point(xn,bylo), width));
            points.insert(std::make_pair(Geom::Point(xn,byhi), width));
            xn -= space;
          }
        }
        if (width != r.height()) {
          points.insert(std::make_pair(Geom::Point(roundup(r.xcenter()),bylo), width));
          points.insert(std::make_pair(Geom::Point(roundup(r.xcenter()),byhi), width));
        }
      }
    }
  }

  return points;
}

Geom::PointWidthSet Router::findBoundaryPoints(const Geom::Rect& r, const int z,
    const Direction dir, const Geom::PointWidthSet& centre) const
{
  Geom::PointWidthSet points;
  if (!boundaryEscape()) return points;
  const bool vert = _cf.isVert(z);
  const bool hor  = _cf.isHor(z);
  const int xc = roundup(r.xcenter()), yc = roundup(r.ycenter());
  const int xlo = roundup(r.xmin()), xhi = roundup(r.xmax());
  const int ylo = roundup(r.ymin()), yhi = roundup(r.ymax());
  if (dir == EAST && hor) {
    const int w = widthx(z);
    points.insert(std::make_pair(Geom::Point(xlo, yc), w));
    points.insert(std::make_pair(Geom::Point(xhi, yc), w));
    if (vert) {
      const bool fits = (r.height() >= w);
      const int plo = fits ? roundup(r.ymin() + w/2) : ylo;
      const int phi = fits ? roundup(r.ymax() - w/2) : yhi;
      for (auto& pp : centre) {
        if (pp.first.y() != yc) continue;
        points.insert(std::make_pair(Geom::Point(pp.first.x(), plo), w));
        points.insert(std::make_pair(Geom::Point(pp.first.x(), phi), w));
      }
    }
  } else if (dir == NORTH && vert) {
    const int w = widthy(z);
    points.insert(std::make_pair(Geom::Point(xc, ylo), w));
    points.insert(std::make_pair(Geom::Point(xc, yhi), w));
    if (hor) {
      const bool fits = (r.width() >= w);
      const int plo = fits ? roundup(r.xmin() + w/2) : xlo;
      const int phi = fits ? roundup(r.xmax() - w/2) : xhi;
      for (auto& pp : centre) {
        if (pp.first.x() != xc) continue;
        points.insert(std::make_pair(Geom::Point(plo, pp.first.y()), w));
        points.insert(std::make_pair(Geom::Point(phi, pp.first.y()), w));
      }
    }
  }
  if (verboseAt(LogLevel::ELEMENT)) {
    for (auto& pp : points) {
      COUT << "pointb : " << pp.first.x() << ',' << pp.first.y() << ',' << pp.second
           << " dir " << ((dir == EAST) ? 'E' : 'N') << " layer " << z
           << (hor ? " H" : "") << (vert ? " V" : "")
           << " pin " << r.str() << '\n';
    }
  }
  return points;
}

void Router::addSourceTargetShapes(const Geom::Rect& r, const int z, const bool src)
{
  if (z >= _minLayer && z <= _maxLayer) {
    // Charge this layer at the cheapest metal rate within RELAX_PIN_SPACINGS
    // spacings of the pin, so a short hop to a neighbouring pin stays on-layer
    // instead of paying for a via pair to escape an expensive layer.
    _cf.addRelaxZone(z, r.bloatby(RELAX_PIN_SPACINGS * spacex(z),
                                  RELAX_PIN_SPACINGS * spacey(z)));
    auto& shapes = (src ? _sourceshapes : _targetshapes);
    if (src) {
      _psources[z] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
    } else {
      _ptargets[z] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
    }
    bool inserted{false};
    for (auto it = shapes[z].begin(); it != shapes[z].end(); ++it) {
      auto s = *it;
      if (s.contains(r)) {
        inserted = true;
        break;
      } else if (r.contains(s)) {
        shapes[z].erase(it);
        shapes[z].insert(r);
        inserted = true;
        break;
      }
    }
    if (!inserted) shapes[z].insert(r);
  }
}

// Escape points are generated per pin rectangle, each lattice anchored on its own
// rectangle's centre, so a net with hundreds of pin shapes contributes hundreds of
// unrelated Hanan lines. Order the candidates by distance from the rectangle's
// centre -- the cheapest ones under offCentreEscapeCost -- so the point that
// survives thinning is the one the cost function already prefers.
static std::vector<std::pair<Geom::Point, int>>
byCentreDistance(const Geom::PointWidthSet& points, const Geom::Rect& r)
{
  std::vector<std::pair<Geom::Point, int>> v(points.begin(), points.end());
  std::sort(v.begin(), v.end(),
    [&r](const std::pair<Geom::Point, int>& a, const std::pair<Geom::Point, int>& b) {
      const long da = std::abs(a.first.x() - r.xcenter()) + std::abs(a.first.y() - r.ycenter());
      const long db = std::abs(b.first.x() - r.xcenter()) + std::abs(b.first.y() - r.ycenter());
      return (da != db) ? (da < db) : (a < b);
    });
  return v;
}

static inline int cellOf(const int v, const int cell)
{
  return (v >= 0) ? (v / cell) : -(((-v) + cell - 1) / cell);
}

void Router::addSourceTarget(const Geom::Rect& r, const int z, const bool src)
{
  if (z < _minLayer || z > _maxLayer) return;
  auto& shapes = (src ? _sourceshapes : _targetshapes);
  auto& pshapes = (src ? _psources : _ptargets);
  auto& dest   = (src ? _sources : _targets);
  int fcost    = (src ? 0 : -1);
  int tcost    = (src ? -1 : 0);
  bool inserted{false};
  for (auto it = shapes[z].begin(); it != shapes[z].end(); ++it) {
    auto s = *it;
    if (s.contains(r)) {
      inserted = true;
      break;
    } else if (r.contains(s)) {
      shapes[z].erase(it);
      shapes[z].insert(r);
      inserted = true;
      break;
    }
  }
  if (!inserted) shapes[z].insert(r);
  pshapes[z] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
  //COUT << "shape : " << r.str() << " z : " << z << '\n';
  const int minw = std::min(baseWidthX(z), baseWidthY(z));
  const bool smallx = (minw <= 0) || (r.width()  < CostFn::SMALL_PIN_WIDTHS * minw);
  const bool smally = (minw <= 0) || (r.height() < CostFn::SMALL_PIN_WIDTHS * minw);
  std::set<std::pair<int, int>> boundaryAdded;
  for (auto dir : {UP, DOWN, EAST, NORTH}) {
    const bool viaEscape = (dir == UP || dir == DOWN);
    const bool smallPin = (dir == EAST) ? smallx : smally;
    const bool biased = viaEscape || smallPin;
    auto points = findValidPoints(r, z, dir);
    //COUT << "num points : " << points.size() << ' ' << "dir : " << dir << '\n';
    Geom::PointWidthSet bpoints;
    if (!viaEscape) {
      for (auto& bp : findBoundaryPoints(r, z, dir, points)) {
        const auto coord = std::make_pair(bp.first.x(), bp.first.y());
        if (points.find(bp) != points.end()) continue;
        if (_nodes.get(coord.first, coord.second, z) && !boundaryAdded.count(coord)) continue;
        bpoints.insert(bp);
        boundaryAdded.insert(coord);
      }
    }
    const int cell = escapeCellSize(z);
    auto& cells = _escapecells[std::make_pair(z, static_cast<int>(dir))];
    bool nearest = true;
    for (auto& pp : byCentreDistance(points, r)) {
      auto& p = pp.first;
      _bbox.merge(p.x(), p.y(), p.x(), p.y());
      if (cell > 0) {
        const bool fresh = cells.insert(std::make_pair(cellOf(p.x(), cell), cellOf(p.y(), cell))).second;
        // the nearest-centre point always survives, so every pin rectangle keeps
        // at least one escape in every direction it had one before
        if (!fresh && !nearest) continue;
      }
      nearest = false;
      int pen = 0;
      if (biased) {
        const int offc = std::abs(p.x() - r.xcenter()) + std::abs(p.y() - r.ycenter());
        pen = static_cast<int>(_cf.offCentreEscapeCost(offc));
      }
      auto n = createNode(p.x(), p.y(), z, nullptr, src ? fcost + pen : fcost, tcost, pen);
      if (!src) n->setTgt(true);
      n->expand(dir, true);
      if ((dir == UP && z >= _maxLayer) || (dir == DOWN && z <= _minLayer)) {
        n->expand(dir, false);
      }
      if (dir == EAST) {
        n->sethwx(pp.second/2);
        n->expand(WEST, true);
      }
      if (dir == NORTH) {
        n->sethwy(pp.second/2);
        n->expand(SOUTH, true);
      }
#if DEBUG
      n->print((src ? "src" : "tgt"));
#endif
      dest.insert(n);
      ++_tgen;
      _bbox.merge(n->x(), n->y(), n->x(), n->y());
    }
    bool nearestb = true;
    for (auto& pp : byCentreDistance(bpoints, r)) {
      auto& p = pp.first;
      _bbox.merge(p.x(), p.y(), p.x(), p.y());
      if (cell > 0) {
        const bool fresh = cells.insert(std::make_pair(cellOf(p.x(), cell), cellOf(p.y(), cell))).second;
        if (!fresh && !nearestb) continue;
      }
      nearestb = false;
      const int offc = std::abs(p.x() - r.xcenter()) + std::abs(p.y() - r.ycenter());
      const int pen = static_cast<int>(_cf.offCentreEscapeCost(offc));
      auto n = createNode(p.x(), p.y(), z, nullptr, src ? fcost + pen : fcost, tcost, pen);
      if (!src) n->setTgt(true);
      n->setNoVia();
      n->setEscAxis(dir == EAST ? 1 : 2);
      n->expand(dir, true);
      if (dir == EAST) {
        n->sethwx(pp.second/2);
        n->expand(WEST, true);
      }
      if (dir == NORTH) {
        n->sethwy(pp.second/2);
        n->expand(SOUTH, true);
      }
      dest.insert(n);
      ++_tgen;
      _bbox.merge(n->x(), n->y(), n->x(), n->y());
    }
  }
}

void Router::insertToPQ(const Node* n)
{
  setexpand(const_cast<Node*>(n), n->parent());
  Node* nn = const_cast<Node*>(n);
  if (inPQ(nn)) { pqSiftUp(nn->pqidx()); return; }
  _pq.push_back(nullptr);
  pqPlace(nn, static_cast<int>(_pq.size()) - 1);
  pqSiftUp(static_cast<int>(_pq.size()) - 1);
#if DEBUG
  n->print("\tadding to pq :");
  if (n->parent()) n->parent()->print("\t\tparent:");
#endif
}

void Router::pqSiftUp(int i)
{
  NodeCostComp better;
  Node* n = _pq[i];
  while (i > 0) {
    const int p = (i - 1) / 2;
    if (!better(n, _pq[p])) break;
    pqPlace(_pq[p], i);
    i = p;
  }
  pqPlace(n, i);
}

void Router::pqSiftDown(int i)
{
  NodeCostComp better;
  const int sz = static_cast<int>(_pq.size());
  Node* n = _pq[i];
  for (;;) {
    const int l = 2 * i + 1;
    if (l >= sz) break;
    const int r = l + 1;
    const int c = (r < sz && better(_pq[r], _pq[l])) ? r : l;
    if (!better(_pq[c], n)) break;
    pqPlace(_pq[c], i);
    i = c;
  }
  pqPlace(n, i);
}

Node* Router::popPQ()
{
  if (_pq.empty()) return nullptr;
  Node* best = _pq[0];
  best->setPQIdx(-1);
  Node* last = _pq.back();
  _pq.pop_back();
  if (!_pq.empty()) { pqPlace(last, 0); pqSiftDown(0); }
  return best;
}

namespace {
// HANAN_DEBUG_XY="x0,y0,x1,y1" (router units): trace search decisions in that box
bool inDebugXYBox(const int x, const int y) {
  static const char* box = std::getenv("HANAN_DEBUG_XY");
  static int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
  static bool parsed = false;
  if (!parsed) {
    parsed = true;
    if (box) sscanf(box, "%d,%d,%d,%d", &x0, &y0, &x1, &y1);
  }
  return box && x >= x0 && x <= x1 && y >= y0 && y <= y1;
}
}

void Router::setexpand(Node* newn, const Node* parent) const
{
  if (parent) {
    newn->setexpand();
    if (newn->z() == parent->z()) {
      if (newn->x() == parent->x()) {
        if (newn->y() < parent->y()) {
          newn->expand(NORTH, false);
        } else if (newn->y() > parent->y()) {
          newn->expand(SOUTH, false);
        }
      } else if (newn->y() == parent->y()) {
        if (newn->x() < parent->x()) {
          newn->expand(EAST, false);
        } else if (newn->x() > parent->x()) {
          newn->expand(WEST, false);
        }
      }
    }
    if (newn->z() < parent->z() || newn->z() >= _maxLayer || newn->z() <_minLayer) newn->expand(UP, false);
    else {
      if (newn->upVia() == nullptr) {
        auto v = (newn->_viaNone & 1) ? nullptr : isViaValid(newn, true);
        if (v) {
          newn->upVia(v);
        } else {
          newn->_viaNone |= 1;
          newn->expand(UP, false);
        }
      }
    }
    if (newn->z() > parent->z() || newn->z() <= _minLayer || newn->z() > _maxLayer) {
      newn->expand(DOWN, false);
      if (inDebugXYBox(newn->x(), newn->y())) {
        COUT << "XYDBG setexpand DOWN-off(no-backtrack) newn(" << newn->x() << ',' << newn->y() << ',' << newn->z()
             << ") parent(" << parent->x() << ',' << parent->y() << ',' << parent->z() << ")\n";
      }
    }
    else {
      if (newn->dnVia() == nullptr) {
        auto v = (newn->_viaNone & 2) ? nullptr : isViaValid(newn, false);
        if (v) {
          newn->dnVia(v);
        } else {
          newn->_viaNone |= 2;
          newn->expand(DOWN, false);
        }
        if (inDebugXYBox(newn->x(), newn->y())) {
          COUT << "XYDBG setexpand DOWN isViaValid=" << (v ? "ok" : "NULL") << " newn(" << newn->x() << ',' << newn->y() << ',' << newn->z()
               << ") parent(" << parent->x() << ',' << parent->y() << ',' << parent->z() << ")\n";
        }
      } else if (inDebugXYBox(newn->x(), newn->y())) {
        COUT << "XYDBG setexpand DOWN cached-via newn(" << newn->x() << ',' << newn->y() << ',' << newn->z()
             << ") parent(" << parent->x() << ',' << parent->y() << ',' << parent->z() << ")\n";
      }
    }
  } else {
    newn->setexpand();
    if (newn->z() >= _maxLayer)  newn->expand(UP, false);
    else if (newn->z() >= _minLayer && newn->z() < _maxLayer) {
      newn->expand(UP, false);
      auto v = isViaValid(newn, true);
      if (v) {
        newn->upVia(v);
        newn->expand(UP, true);
      }
    }
    if (newn->z() <= _minLayer) newn->expand(DOWN, false);
    else if (newn->z() > _minLayer && newn->z() <= _maxLayer) {
      newn->expand(DOWN, false);
      auto v = isViaValid(newn, false);
      if (v) {
        newn->dnVia(v);
        newn->expand(DOWN, true);
      }
    }
  }
  if (newn->noVia()) {
    newn->expand(UP, false);
    newn->expand(DOWN, false);
  }
  if (parent && newn->viaup() && viaCrowdsPath(newn, newn->z() + 1)) newn->expand(UP, false);
  if (parent && newn->viadown() && viaCrowdsPath(newn, newn->z() - 1)) newn->expand(DOWN, false);
  if (!parent && newn->escAxis() == 1) {
    newn->expand(NORTH, false);
    newn->expand(SOUTH, false);
  } else if (!parent && newn->escAxis() == 2) {
    newn->expand(EAST, false);
    newn->expand(WEST, false);
  }
  if (_cf.hcost(newn->z()) == _cf.vcost(newn->z()) && _cf.hcost(newn->z()) >= COST_MAX) {
    newn->expand(NORTH, false);
    newn->expand(SOUTH, false);
    newn->expand(EAST, false);
    newn->expand(WEST, false);
  }
}

bool Router::patternViasCrowd(const std::vector<PatWp>& w) const
{
  for (size_t i = 1; i < w.size(); ++i) {
    if (w[i].x != w[i - 1].x || w[i].y != w[i - 1].y || w[i].z == w[i - 1].z) continue;
    const int lo = std::min(w[i].z, w[i - 1].z), c = _aboveViaLayer[lo];
    if (c < 0) continue;
    for (size_t j = i + 1; j < w.size(); ++j) {
      if (w[j].x != w[j - 1].x || w[j].y != w[j - 1].y || std::min(w[j].z, w[j - 1].z) != lo) continue;
      if (w[j].z == w[j - 1].z || (w[j].x == w[i].x && w[j].y == w[i].y)) continue;
      if (std::abs(w[j].x - w[i].x) < _widthx[c] + drcSpaceX(c)
          && std::abs(w[j].y - w[i].y) < _widthy[c] + drcSpaceY(c)) return true;
    }
  }
  return false;
}

bool Router::viaCrowdsPath(const Node* n, const int zto) const
{
  const int c = (zto > n->z()) ? _aboveViaLayer[n->z()] : _belowViaLayer[n->z()];
  if (c < 0) return false;
  const int reachx = _widthx[c] + drcSpaceX(c), reachy = _widthy[c] + drcSpaceY(c);
  const int lo = std::min(n->z(), zto);
  int walked = 0;
  const Node* p = n;
  for (int depth = 0; depth < PATH_VIA_DEPTH && p->parent(); ++depth) {
    const Node* q = p->parent();
    if (q->x() == p->x() && q->y() == p->y()) {
      if (std::min(p->z(), q->z()) == lo && std::abs(p->z() - q->z()) == 1
          && (p->x() != n->x() || p->y() != n->y())
          && std::abs(p->x() - n->x()) < reachx && std::abs(p->y() - n->y()) < reachy) return true;
    } else {
      walked += std::abs(p->x() - q->x()) + std::abs(p->y() - q->y());
      if (walked >= std::max(reachx, reachy)) return false;
    }
    p = q;
  }
  return false;
}

void Router::checkAndInsert(Node* newn, const Node* n)
{
  if (isSource(newn)) {
#if DEBUG
    newn->print("trying to add source node : ");
#endif
    return;
  }
  if (newn->tgt() && !newn->alongEscAxis(n->x(), n->y(), n->z())) return;
#if DEBUG
  newn->print("newn bef :");
  if (newn->parent()) {
    newn->parent()->print("newn parent bef :");
  }
#endif
  if (newn->cost() < 0) {
    if (newn->parent() != n) newn->setParent(n);
    evalCost(newn);
    insertToPQ(newn);
    if (n->z() == newn->z()) {
      if (n->x() == newn->x()) {
        newn->sethwy(n->hwy());
      } else {
        newn->sethwx(n->hwx());
      }
    }
    if (inDebugXYBox(newn->x(), newn->y())) {
      COUT << "XYDBG first-visit newn(" << newn->x() << ',' << newn->y() << ',' << newn->z()
           << ") fcost=" << newn->fcost() << " tcost=" << (newn->cost() - newn->fcost())
           << " from n(" << n->x() << ',' << n->y() << ',' << n->z() << ")\n";
    }
  } else if (newn->parent() != n) {
    auto oldfcost = newn->fcost();
    auto oldparent = newn->parent();
    const bool queued = inPQ(newn);
    newn->setParent(n);
    if (n->z() == newn->z()) {
      if (n->x() == newn->x()) {
        newn->sethwy(n->hwy());
      } else {
        newn->sethwx(n->hwx());
      }
    }
    evalFCost(newn);
    if (inDebugXYBox(newn->x(), newn->y())) {
      COUT << "XYDBG revisit newn(" << newn->x() << ',' << newn->y() << ',' << newn->z()
           << ") oldfcost=" << oldfcost << " newfcost=" << newn->fcost()
           << " queued=" << queued << " from n(" << n->x() << ',' << n->y() << ',' << n->z()
           << ") oldparent(" << (oldparent ? oldparent->x() : -1) << ',' << (oldparent ? oldparent->y() : -1)
           << ',' << (oldparent ? oldparent->z() : -1) << ")\n";
    }
    if (newn->fcost() >= oldfcost) {
      // no strict improvement (a tie must not reopen a node)
      newn->setParent(oldparent);
      newn->setFCost(oldfcost);
    } else if (queued) {
      // cost only went down, so the node just moves up from the slot it is in
      setexpand(newn, newn->parent());
      pqImproved(newn);
    } else {
      // improved after being closed: reopen only on request (HANAN_REOPEN=1);
      // measured as pure cost, see docs/ROUTING_NOTES.md
      static const bool reopen = std::getenv("HANAN_REOPEN") != nullptr;
      if (reopen) insertToPQ(newn);
    }
  }
#if DEBUG
  newn->print("newn aft :");
  if (newn->parent()) {
    newn->parent()->print("newn parent aft :");
  }
#endif
}

int Router::snap(const Node* n, const bool vert, const bool up) const
{
  int snapc = (vert ? (up ? _bbox.ymin() : _bbox.ymax())
      : (up ? _bbox.xmin() : _bbox.xmax()));
  const auto& grid = (vert ? _hanangridv[n->z()] : _hanangridh[n->z()]);
  if (!grid.empty()) {
    int pos = n->y(), lkp = n->x();
    if (vert) {
      std::swap(pos, lkp);
    }
    auto itp = grid.find(pos);
    if (itp != grid.end()) {
      for (const auto& r : itp->second) {
        if (lkp >= r.first && lkp <= r.second) {
          snapc = (up ? r.second : r.first);
          break;
        }
      }
    } else {
      snapc = (vert ? n->y() : n->x());
      //snapc = (vert ? (up ? _bbox.ymax() : _bbox.ymin())
      //    : (up ? _bbox.xmax() : _bbox.xmin()));
    }
  }
  return snapc;
}

void Router::getTargetGrid(std::vector<int>& s, const Node* n, const bool vert, const int snapc)
{
  refreshTargetIndex();
  const auto& v = vert ? _tys : _txs;
  const int c = vert ? n->y() : n->x();
  const int minc = std::min(c, snapc), maxc = std::max(c, snapc);
  for (auto it = std::upper_bound(v.begin(), v.end(), minc); it != v.end() && *it < maxc; ++it) s.push_back(*it);
}

void Router::getAdjacentGrid(std::vector<int>& s, const Node* n, const bool above, const bool up, const int snapc)
{
  int adjLayer = (above ? (n->z() < _maxLayer ? n->z() + 1 : -1) : (n->z() > _minLayer ? n->z() - 1 : -1));
  if (adjLayer >= 0) {
    auto vert = _cf.isVert(n->z());
    const auto& grid = (vert ? _hanangridh[adjLayer] : _hanangridv[adjLayer]);
    if (!grid.empty()) {
      const int coord = (vert ? n->y() : n->x());
      const int lo = up ? coord : snapc;
      const int hi = up ? snapc : coord;
      for (auto it = grid.upper_bound(lo); it != grid.end() && it->first < hi; ++it) {
        s.push_back(it->first);
      }
    }
  }
}

void Router::getCrossGrid(std::vector<int>& s, const Node* n, const bool vert, const int snapc)
{
  const auto& grid = vert ? _hanangridh[n->z()] : _hanangridv[n->z()];
  if (grid.empty()) return;
  const int from = vert ? n->y() : n->x();
  const int lkp = vert ? n->x() : n->y();
  const int lo = std::min(from, snapc);
  const int hi = std::max(from, snapc);
  for (auto it = grid.lower_bound(lo); it != grid.end() && it->first < hi; ++it) {
    if (it->first <= lo) continue;
    for (const auto& r : it->second) {
      if (lkp >= r.first && lkp <= r.second) { s.push_back(it->first); break; }
    }
  }
}

void Router::expandNode(const Node* n1)
{
  auto n = const_cast<Node*>(n1);
  if (n->closed()) return;
#if DEBUG
  n->print("expanding node :");
#endif
  if (inDebugXYBox(n->x(), n->y())) {
    COUT << "XYDBG expand n(" << n->x() << ',' << n->y() << ',' << n->z() << ") fcost=" << n->fcost()
         << " viaup=" << n->viaup() << " viadown=" << n->viadown()
         << " N=" << n->expandnorth() << " S=" << n->expandsouth() << " E=" << n->expandeast() << " W=" << n->expandwest() << "\n";
  }

  Node* newn{nullptr};
  if (n->viadown()) {
#if DEBUG
    COUT << "\texpanding via down\n";
#endif
    newn = createNode(n->x(), n->y(), n->z() - 1, n);
    checkAndInsert(newn, n);
  }
  if (n->viaup()) {
#if DEBUG
    COUT << "\texpanding via up\n";
#endif
    newn = createNode(n->x(), n->y(), n->z() + 1, n);
    checkAndInsert(newn, n);
  }

  const bool horiz = _cf.isHor(n->z());
  const bool vert = _cf.isVert(n->z());
  if (horiz) {
    if (n->x() < _bbox.xmin()) {
      n->expand(EAST, false);
    }
    if (n->x() > _bbox.xmax()) {
      n->expand(WEST, false);
    }
  } else {
    n->expand(EAST, false);
    n->expand(WEST, false);
  }
  if (vert) {
    if (n->y() < _bbox.ymin()) {
      n->expand(NORTH, false);
    }
    if (n->y() > _bbox.ymax()) {
      n->expand(SOUTH, false);
    }
  } else {
    n->expand(NORTH, false);
    n->expand(SOUTH, false);
  }

  // reused across the four directions; sorted and de-duplicated before use so
  // the iteration order is exactly what the old std::set gave
  std::vector<int>& gridpos = _gridposbuf;
  gridpos.clear();
  // Each of the lists appended to it (grid lines above and below, target and crossing
  // coordinates) comes out ascending, so the runs are merged, not the whole sorted.
  std::vector<size_t>& runs = _gridrunbuf;
  std::vector<size_t>& merged = _gridrunbuf2;
  auto orderGridPos = [&gridpos, &runs, &merged]() {
    runs.clear();
    runs.push_back(0);
    for (size_t i = 1; i < gridpos.size(); ++i)
      if (gridpos[i] < gridpos[i - 1]) runs.push_back(i);
    runs.push_back(gridpos.size());
    while (runs.size() > 2) {
      const size_t k = runs.size() - 1;        // runs[r] .. runs[r + 1] is run r
      merged.clear();
      merged.push_back(runs[0]);
      for (size_t r = 0; r + 2 <= k; r += 2) {
        std::inplace_merge(gridpos.begin() + runs[r], gridpos.begin() + runs[r + 1], gridpos.begin() + runs[r + 2]);
        merged.push_back(runs[r + 2]);
      }
      if (k % 2) merged.push_back(runs[k]);
      runs.swap(merged);
    }
    gridpos.erase(std::unique(gridpos.begin(), gridpos.end()), gridpos.end());
  };
  if (n->expandwest()) {
#if DEBUG
    COUT << "\texpanding left\n";
#endif
    int snapc = snap(n, false, false);
#if DEBUG
    COUT << "\t\tsnapcd : " << snapc << '\n';
#endif
    newn = nullptr;
    if (snapc < n->x()) {
      newn = createNode(snapc, n->y(), n->z(), n);
    }
    if (newn) checkAndInsert(newn, n);
    getAdjacentGrid(gridpos, n, true, false, snapc);
    getAdjacentGrid(gridpos, n, false, false, snapc);
    getTargetGrid(gridpos, n, false, snapc);
    getCrossGrid(gridpos, n, false, snapc);
    orderGridPos();
    auto cur = _nodes.cursor(true, n->x(), n->y(), n->z());
    for (auto &pos : gridpos) {
#if DEBUG
      COUT << "\t\tgrid pos : " << pos << '\n';
#endif
      if (pos < n->x()) {
        newn = createNodeOn(cur, pos, n->y(), n->z(), n);
        if (newn) checkAndInsert(newn, n);
      }
    }
    gridpos.clear();
  }
  if (n->expandeast()) {
#if DEBUG
    COUT << "\texpanding right\n";
#endif
    Node* newn{nullptr};
    int snapc = snap(n, false, true);
#if DEBUG
    COUT << "\t\tsnapcu : " << snapc << '\n';
#endif
    newn = nullptr;
    if (snapc > n->x()) {
      newn = createNode(snapc, n->y(), n->z(), n);
      if (newn) checkAndInsert(newn, n);
    }
    getAdjacentGrid(gridpos, n, true, true, snapc);
    getAdjacentGrid(gridpos, n, false, true, snapc);
    getTargetGrid(gridpos, n, false, snapc);
    getCrossGrid(gridpos, n, false, snapc);
    orderGridPos();
    auto cur = _nodes.cursor(true, n->x(), n->y(), n->z());
    for (auto &pos : gridpos) {
#if DEBUG
      COUT << "\t\tgrid pos : " << pos << '\n';
#endif
      if (pos > n->x()) {
        newn = createNodeOn(cur, pos, n->y(), n->z(), n);
        if (newn) checkAndInsert(newn, n);
      }
    }
    gridpos.clear();
  }
  if (n->expandsouth()) {
#if DEBUG
    COUT << "\texpanding down\n";
#endif
    int snapc = snap(n, true, false);
#if DEBUG
    COUT << "\t\tsnapcd : " << snapc << '\n';
#endif
    newn = nullptr;
    if (snapc < n->y()) {
      newn = createNode(n->x(), snapc, n->z(), n);
    }
    if (newn) checkAndInsert(newn, n);
    getAdjacentGrid(gridpos, n, true, false, snapc);
    getAdjacentGrid(gridpos, n, false, false, snapc);
    getTargetGrid(gridpos, n, true, snapc);
    getCrossGrid(gridpos, n, true, snapc);
    orderGridPos();
    auto cur = _nodes.cursor(false, n->x(), n->y(), n->z());
    for (auto &pos : gridpos) {
#if DEBUG
      COUT << "\t\tgrid pos : " << pos << '\n';
#endif
      if (pos < n->y()) {
        newn = createNodeOn(cur, n->x(), pos, n->z(), n);
        if (newn) checkAndInsert(newn, n);
      }
    }
    gridpos.clear();
  }
  if (n->expandnorth()) {
#if DEBUG
    COUT << "\texpanding up\n";
#endif
    Node* newn{nullptr};
    int snapc = snap(n, true, true);
#if DEBUG
    COUT << "\t\tsnapcu : " << snapc << '\n';
#endif
    newn = nullptr;
    if (snapc > n->y()) {
      newn = createNode(n->x(), snapc, n->z(), n);
    }
    if (newn) checkAndInsert(newn, n);
    getAdjacentGrid(gridpos, n, true, true, snapc);
    getAdjacentGrid(gridpos, n, false, true, snapc);
    getTargetGrid(gridpos, n, true, snapc);
    getCrossGrid(gridpos, n, true, snapc);
    orderGridPos();
    auto cur = _nodes.cursor(false, n->x(), n->y(), n->z());
    for (auto &pos : gridpos) {
#if DEBUG
      COUT << "\t\tgrid pos : " << pos << '\n';
#endif
      if (pos > n->y()) {
        newn = createNodeOn(cur, n->x(), pos, n->z(), n);
        if (newn) checkAndInsert(newn, n);
      }
    }
    gridpos.clear();
  }
  n->resetexpand();
}

void Router::insertRange(IntRangeSet& s, const IntPair& r)
{
  IntPair rc = r;
#if DEBUG
  COUT << "insert range : " << rc.first << ' ' << rc.second << '\n';
#endif
  // Entries are sorted and disjoint, and rc only grows as it absorbs them, so
  // everything it overlaps is one contiguous run.
  size_t lo = 0, hi = 0;
  bool absorbed = false;
  for (size_t i = 0; i < s.size(); ++i) {
    if (s[i].first > rc.second) break;
    if (s[i].second >= rc.first) {
      rc.first = std::min(s[i].first, rc.first);
      rc.second = std::max(s[i].second, rc.second);
      if (!absorbed) { lo = i; absorbed = true; }
      hi = i + 1;
    }
  }
  if (absorbed) {
    s.erase(s.begin() + lo, s.begin() + hi);
  } else {
    lo = 0;
    while (lo < s.size() && IntPairComp()(s[lo], rc)) ++lo;
  }
  s.insert(s.begin() + lo, rc);
}

void Router::invertRange(IntRangeSet& s, const bool vert)
{
  IntRangeSet sout;
  int start = _bbox.xmin(), end = _bbox.xmax();
  if (vert) {
    start = _bbox.ymin();
    end = _bbox.ymax();
  }
  sout.reserve(s.size() + 1);
  for (auto &r : s) {
#if DEBUG
    COUT << "r : " << r.first << ' ' << r.second << '\n';
#endif
    if (r.first >= start) {
      sout.emplace_back(start, r.first);
    }
    start = r.second;
  }
  sout.emplace_back(start, end);
  s.swap(sout);
}

namespace {
// Searches of one net, and the passes that reroute it, split the same obstacle sets again and again (96% of the calls
// on ring_vco). The recent splits (a search makes about 20, over its layers) are kept per thread and reused when the input is the same, compared in full.
template <typename K, typename V> class RecentCache {
  private:
    struct Entry { uint64_t h; K k; V v; };
    std::vector<Entry> _e;
    size_t _next{0};
    static const size_t N = 96;
  public:
    const V* find(const uint64_t h, const K& k) const
    {
      for (const auto& e : _e) if (e.h == h && e.k == k) return &e.v;
      return nullptr;
    }
    const V& put(const uint64_t h, K k, V v)
    {
      if (_e.size() < N) { _e.push_back(Entry{h, std::move(k), std::move(v)}); return _e.back().v; }
      Entry& e = _e[_next];
      _next = (_next + 1) % N;
      e = Entry{h, std::move(k), std::move(v)};
      return e.v;
    }
};
inline uint64_t mixIn(uint64_t h, const int v)
{
  return (h ^ static_cast<uint32_t>(v)) * 1099511628211ULL;
}
}

// get_max_rectangles of ps, from the recent cache when ps is one of the sets split lately
static const PRects& maxRectangles(const PolySet& ps)
{
  std::vector<int> key;
  key.reserve(static_cast<size_t>(ps.size()) * 3);
  uint64_t h = 1469598103934665603ULL;
  for (auto it = ps.begin(); it != ps.end(); ++it) {
    key.push_back(it->first);
    key.push_back(it->second.first);
    key.push_back(it->second.second);
    h = mixIn(mixIn(mixIn(h, it->first), it->second.first), it->second.second);
  }
  thread_local RecentCache<std::vector<int>, PRects> cache;
  if (const PRects* hit = cache.find(h, key)) return *hit;
  PRects prects;
  get_max_rectangles(prects, ps);
  return cache.put(h, std::move(key), std::move(prects));
}

// ps grown by sx and sy (none when both are 0) as polygons with holes, from a recent cache like maxRectangles'
static const PPolyWHs& polygonsWithHoles(const PolySet& ps, const int sx, const int sy)
{
  std::vector<int> key;
  key.reserve(static_cast<size_t>(ps.size()) * 3 + 2);
  key.push_back(sx);
  key.push_back(sy);
  uint64_t h = mixIn(mixIn(1469598103934665603ULL, sx), sy);
  for (auto it = ps.begin(); it != ps.end(); ++it) {
    key.push_back(it->first);
    key.push_back(it->second.first);
    key.push_back(it->second.second);
    h = mixIn(mixIn(mixIn(h, it->first), it->second.first), it->second.second);
  }
  thread_local RecentCache<std::vector<int>, PPolyWHs> cache;
  if (const PPolyWHs* hit = cache.find(h, key)) return *hit;
  PPolyWHs pwhs;
  if (sx > 0 || sy > 0) {
    PolySet bloated(ps);
    bloated.bloat(sx, sx, sy, sy);
    bloated.get(pwhs);
  } else {
    ps.get(pwhs);
  }
  return cache.put(h, std::move(key), std::move(pwhs));
}

void splitRects(Geom::Rects& rects, const PolySet& ps, const Geom::Rect& bbox, const int sx, const int sy)
{
  const PRects& prects = maxRectangles(ps);
  rects.reserve(prects.size() + rects.size());
  for (auto& r : prects) {
    Geom::Rect rect(bp::xl(r) - sx, bp::yl(r) - sy, bp::xh(r) + sx, bp::yh(r) + sy);
    if (rect.overlaps(bbox)) {
      rects.emplace_back(rect);
    }
  }
}

Geom::Rects splitRects(const Geom::Rects& tobs)
{
  PolySet ps;
  for (auto& obs : tobs) {
    auto r = obs.bloatby(-1);
    ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
  }
  const PRects& prects = maxRectangles(ps);
  Geom::Rects rects;
  rects.reserve(prects.size());
  for (auto& r : prects) {
    rects.emplace_back(bp::xl(r) - 1, bp::yl(r) - 1, bp::xh(r) + 1, bp::yh(r) + 1);
  }
  return rects;
}

/*static bool overlaps(const PPoly& p1, const PPoly& p2)
{
  PolySet ps1;
  ps1 = p1;
  PRects rects1;
  get_rectangles(rects1, ps1);
  PolySet ps2;
  ps2 = p2;
  PRects rects2;
  get_rectangles(rects2, ps2);
  for (auto& r1 : rects1) {
    for (auto& r2 : rects2) {
      if (intersects(r1, r2)) return true;
    }
  }
  return false;
}*/

static inline int snapLow(const int v, const int prec)
{
  if (prec == 0) return v;
  const int r = v % prec;
  return (r != 0) ? (v - r) : v;
}

static inline int snapHigh(const int v, const int prec)
{
  if (prec == 0) return v;
  const int r = v % prec;
  return (r != 0) ? (v + (prec - r)) : v;
}

template <class Iter>
static void addRingCoords(Iter first, Iter last, const Geom::Rect& bbox, const int prec,
    std::set<int>& xcoords, std::set<int>& ycoords)
{
  std::vector<typename std::iterator_traits<Iter>::value_type> pts(first, last);
  const size_t n = pts.size();
  if (n < 3) return;
  long long area2 = 0;
  for (size_t i = 0; i < n; ++i) {
    const auto& p = pts[i];
    const auto& q = pts[(i + 1) % n];
    area2 += static_cast<long long>(p.x()) * q.y() - static_cast<long long>(q.x()) * p.y();
  }
  const bool ccw = (area2 > 0);
  for (size_t i = 0; i < n; ++i) {
    const auto& p = pts[i];
    const auto& q = pts[(i + 1) % n];
    if (p.x() == q.x() && p.y() == q.y()) continue;
    if (p.x() == q.x()) {
      if (std::min(p.y(), q.y()) > bbox.ymax() || std::max(p.y(), q.y()) < bbox.ymin()) continue;
      const int x = ((q.y() > p.y()) == ccw) ? snapHigh(p.x(), prec) : snapLow(p.x(), prec);
      if (x >= bbox.xmin() && x <= bbox.xmax()) xcoords.insert(x);
    } else if (p.y() == q.y()) {
      if (std::min(p.x(), q.x()) > bbox.xmax() || std::max(p.x(), q.x()) < bbox.xmin()) continue;
      const int y = ((q.x() > p.x()) == ccw) ? snapLow(p.y(), prec) : snapHigh(p.y(), prec);
      if (y >= bbox.ymin() && y <= bbox.ymax()) ycoords.insert(y);
    }
  }
}

void coverHoles(PolySet& ps, const PolySet& src, const PolySet& tgt)
{
  const PPolyWHs& pwhs = polygonsWithHoles(ps, 0, 0);
  PRect bboxs, bboxt;
  bool valids = extents(bboxs, src);
  bool validh = extents(bboxt, tgt);
  for (auto& pwh : pwhs) {
    for (auto ith = pwh.begin_holes(); ith != pwh.end_holes(); ++ith) {
      PRect bbox;
      if (extents(bbox, *ith) && (!valids || !intersects(bbox, bboxs)) && (!validh || !intersects(bbox, bboxt))) {
        ps += bbox;
      }
    }
  }
}


void Router::generateHananGrid()
{
  for (auto& l : _ptobstacles) {
    auto its = _psources.find(l.first);
    auto ith = _ptargets.find(l.first);
    coverHoles(l.second, ((its != _psources.end()) ? its->second : PolySet()),
        ((ith != _ptargets.end()) ? ith->second : PolySet()));
  }
  // corridor walls are added below: after coverHoles, width/2 halo only
  for (auto& l : _ptobstacles) {
    auto its = _psources.find(l.first);
    auto ith = _ptargets.find(l.first);
    if (its != _psources.end()) {
      l.second -= its->second;
    }
    if (ith != _ptargets.end()) {
      l.second -= ith->second;
    }
  }
  _hanangridh.clear();
  _hanangridh.resize(_maxLayer + 1);
  _hanangridv.clear();
  _hanangridv.resize(_maxLayer + 1);
  std::set<int> xcoords, ycoords;
  int bloat(0);
  for (auto l = _minLayer; l <= _maxLayer; ++l) {
    bloat = std::max(_spacex[l], bloat);
    bloat = std::max(_spacey[l], bloat);
  }
  _bbox.expand(bloat * 4);
  _bbox.AND(_mbox);
  _ltree.clear();
  _tobstacles.clear();
  for (auto l = _minLayer; l <= _maxLayer; ++l) {
    auto box = _bbox;
    //box.bloat(_bbox.width(), _bbox.height());
    _tobstacles[l].push_back(Geom::Rect(box.xmin() - 100, box.ymin(), box.xmin() - 50, box.ymax()));
    _tobstacles[l].push_back(Geom::Rect(box.xmin(), box.ymin() - 100, box.xmax(), box.ymin() - 50));
    _tobstacles[l].push_back(Geom::Rect(box.xmax() + 50, box.ymin(), box.xmax() + 100, box.ymax()));
    _tobstacles[l].push_back(Geom::Rect(box.xmin(), box.ymax() + 50, box.xmax(), box.ymax() + 100));
  }
  for (auto& l : _ptobstacles) {
    int sx{0}, sy{0};
    auto& layer = l.first;
    if (layer < static_cast<int>(_widthx.size())) {
      sx = spacex(layer) + (layer <= _maxLayer ? ((widthy(layer) % 2 == 0) ? widthy(layer)/2 : (widthy(layer)/2 + 1)) : 0);
      sy = spacey(layer) + (layer <= _maxLayer ? ((widthx(layer) % 2 == 0) ? widthx(layer)/2 : (widthx(layer)/2 + 1)) : 0);
    }
    splitRects(_tobstacles[l.first], l.second, _bbox, sx, sy);
    _tobstacles[l.first] = splitRects(_tobstacles[l.first]);
  }
  auto wallHalo = [&](const int layer, int& sx, int& sy) {
    sx = sy = 0;
    if (layer < static_cast<int>(_widthx.size()) && layer <= _maxLayer) {
      sx = (widthy(layer) % 2 == 0) ? widthy(layer)/2 : (widthy(layer)/2 + 1);
      sy = (widthx(layer) % 2 == 0) ? widthx(layer)/2 : (widthx(layer)/2 + 1);
    }
  };
  for (auto& l : _ptobstaclesNoHole) {
    int sx, sy;
    wallHalo(l.first, sx, sy);
    splitRects(_tobstacles[l.first], l.second, _bbox, sx, sy);
    _tobstacles[l.first] = splitRects(_tobstacles[l.first]);
  }
  for (auto& it: _tobstacles) {
    _ltree.emplace(it.first, Geom::RTree2D(it.second));
  }
  auto ringCoords = [&](const PolySet& ps, const int sx, const int sy) {
    const PPolyWHs& pwhs = polygonsWithHoles(ps, sx, sy);
    for (auto& pwh : pwhs) {
      addRingCoords(pwh.begin(), pwh.end(), _bbox, _precision, xcoords, ycoords);
      for (auto ith = pwh.begin_holes(); ith != pwh.end_holes(); ++ith) {
        addRingCoords(ith->begin(), ith->end(), _bbox, _precision, xcoords, ycoords);
      }
    }
  };
  for (auto& l : _ptobstacles) {
    if (l.first > _maxLayer) continue;
    const auto layer = l.first;
    int sx{0}, sy{0};
    if (layer < static_cast<int>(_widthx.size())) {
      sx = spacex(layer) + ((widthy(layer) % 2 == 0) ? widthy(layer)/2 : (widthy(layer)/2 + 1));
      sy = spacey(layer) + ((widthx(layer) % 2 == 0) ? widthx(layer)/2 : (widthx(layer)/2 + 1));
    }
    ringCoords(l.second, sx, sy);
  }
  for (auto& l : _ptobstaclesNoHole) {
    if (l.first > _maxLayer) continue;
    int sx, sy;
    wallHalo(l.first, sx, sy);
    ringCoords(l.second, sx, sy);
  }
  for (bool src : {true, false}) {
    for (auto& s : (src ? _sources : _targets)) {
      xcoords.insert(s->x());
      ycoords.insert(s->y());
    }
  }
  if (_seedCorridor) {
    xcoords.insert(_seedXCoords.begin(), _seedXCoords.end());
    ycoords.insert(_seedYCoords.begin(), _seedYCoords.end());
  }
  // a coupling zone's boundary is where the cost of sliding a run changes slope: it must be a grid line
  xcoords.insert(_zoneXCoords.begin(), _zoneXCoords.end());
  ycoords.insert(_zoneYCoords.begin(), _zoneYCoords.end());
  if (_padHaloLines) {
    // -padhalo: grid lines where a via pad, not just a wire, clears an obstacle
    for (auto z = _minLayer; z <= _maxLayer; ++z) {
      int px = 0, py = 0;
      auto pads = [&](const Vias& vs, const bool lower) {
        for (const auto& v : vs) {
          const Geom::Rect& p = lower ? v->lpad() : v->upad();
          px = std::max(px, p.width() / 2 + spacex(z));
          py = std::max(py, p.height() / 2 + spacey(z));
        }
      };
      if (z < static_cast<int>(_upVias.size())) pads(_upVias[z], true);   // via above z: its lower pad sits on z
      if (z < static_cast<int>(_dnVias.size())) pads(_dnVias[z], false);  // via below z: its upper pad sits on z
      if (px <= 0 && py <= 0) continue;
      for (const LayerPolySet* lps : {&_ptobstacles, &_ptobstaclesNoHole}) {
        auto it = lps->find(z);
        if (it != lps->end()) ringCoords(it->second, px, py);
      }
    }
  }
  // drop coordinates whose grid line never crosses the corridor (pins kept)
  if (!_corridorBands.empty()) {
    int slack = 0;
    for (auto l = _minLayer; l <= _maxLayer; ++l) {
      slack = std::max(slack, std::max(widthx(l), widthy(l)) / 2 + 1);
    }
    std::set<int> pinx, piny;
    for (bool src : {true, false}) {
      for (auto& s : (src ? _sources : _targets)) { pinx.insert(s->x()); piny.insert(s->y()); }
    }
    auto crosses = [&](const int c, const bool xaxis) {
      for (const auto& b : _corridorBands) {
        if (xaxis ? (c >= b.xmin() - slack && c <= b.xmax() + slack)
                  : (c >= b.ymin() - slack && c <= b.ymax() + slack)) return true;
      }
      return false;
    };
    size_t droppedx = 0, droppedy = 0;
    for (auto it = xcoords.begin(); it != xcoords.end(); ) {
      if (!pinx.count(*it) && !crosses(*it, true)) { it = xcoords.erase(it); ++droppedx; } else ++it;
    }
    for (auto it = ycoords.begin(); it != ycoords.end(); ) {
      if (!piny.count(*it) && !crosses(*it, false)) { it = ycoords.erase(it); ++droppedy; } else ++it;
    }
    if (verboseAt(LogLevel::ELEMENT) && (droppedx || droppedy)) {
      COUT << "corridor prune : dropped " << droppedx << " x and " << droppedy
           << " y coordinate(s) whose grid line never crosses the corridor; "
           << xcoords.size() << " x, " << ycoords.size() << " y remain\n";
    }
  }
  // Dense device arrays put obstacle corners a few nanometres apart, and a wire
  // cannot use two tracks closer together than its own width plus spacing. Those
  // extra coordinates cost a grid line each -- and a grid line costs on every
  // expansion that crosses it.
  //
  // The thinning is local, not uniform: a run of coordinates packed tighter than
  // one pitch is a dense cluster and gets thinned to roughly one per pitch, while
  // anything already spread out is left exactly as it is, so sparse regions keep
  // every track they had. Cluster ends survive because they are the obstacle
  // boundaries that make a track legal, and any coordinate crossing a pin
  // survives outright -- thinning the grid over a pin costs escapes, which is
  // the one thing this router cannot afford.
  if (_gridprune > 0) {
    int pitch = INT_MAX;
    for (auto l = _minLayer; l <= _maxLayer; ++l) {
      pitch = std::min(pitch, std::min(widthx(l) + spacex(l), widthy(l) + spacey(l)));
    }
    const int keepapart = (pitch == INT_MAX) ? 0 : (pitch * _gridprune) / 100;
    if (keepapart > 0) {
      for (auto axis : {0, 1}) {
        auto& coords = (axis == 0) ? xcoords : ycoords;
        // spans of every pin this wire may start or end on, plus the seeded points
        std::vector<IntPair> pinspans;
        std::set<int> pinpoints;
        for (const auto* m : {&_sourceshapes, &_targetshapes}) {
          for (const auto& l : *m) {
            for (const auto& r : l.second) {
              pinspans.emplace_back(axis == 0 ? r.xmin() : r.ymin(),
                                    axis == 0 ? r.xmax() : r.ymax());
            }
          }
        }
        std::sort(pinspans.begin(), pinspans.end());
        for (bool src : {true, false}) {
          for (const auto& s : (src ? _sources : _targets)) {
            pinpoints.insert(axis == 0 ? s->x() : s->y());
          }
        }
        auto onPin = [&pinspans](const int c) {
          auto it = std::upper_bound(pinspans.begin(), pinspans.end(),
                                     std::make_pair(c, INT_MAX));
          if (it == pinspans.begin()) return false;
          --it;
          // spans are sorted by low edge; scan back over the few that can cover c
          for (; ; --it) {
            if (it->second >= c) return true;
            if (it == pinspans.begin()) break;
          }
          return false;
        };

        const std::vector<int> c(coords.begin(), coords.end());
        std::set<int> kept;
        size_t i = 0;
        size_t clusters = 0, thinned = 0;
        while (i < c.size()) {
          size_t j = i;
          while (j + 1 < c.size() && c[j + 1] - c[j] < keepapart) ++j;
          if (j - i + 1 < DENSE_CLUSTER) {          // sparse here: keep it all
            for (size_t k = i; k <= j; ++k) kept.insert(c[k]);
          } else {
            ++clusters;
            int last = INT_MIN;
            for (size_t k = i; k <= j; ++k) {
              const int x = c[k];
              if (k == i || k == j || pinpoints.count(x) || onPin(x) ||
                  (axis == 0 ? _zoneXCoords : _zoneYCoords).count(x) ||
                  last == INT_MIN || x - last >= keepapart) {
                kept.insert(x);
                last = x;
              } else {
                ++thinned;
              }
            }
          }
          i = j + 1;
        }
        if (verboseAt(LogLevel::ELEMENT)) {
          COUT << "grid prune : axis " << axis << ' ' << coords.size() << " -> "
               << kept.size() << " coordinate(s); " << thinned << " dropped from "
               << clusters << " dense cluster(s), " << keepapart << " apart\n";
        }
        coords.swap(kept);
      }
    }
  }
  if (!_zoneXCoords.empty() || !_zoneYCoords.empty()) {
    // zone lines inside the search box that made it into the grid (the corridor prune may drop lines outside it)
    size_t nx = 0, ny = 0, inx = 0, iny = 0;
    for (const int x : _zoneXCoords)
      if (x >= _bbox.xmin() && x <= _bbox.xmax()) { ++nx; inx += xcoords.count(x); }
    for (const int y : _zoneYCoords)
      if (y >= _bbox.ymin() && y <= _bbox.ymax()) { ++ny; iny += ycoords.count(y); }
    COUT_AT(LogLevel::NET) << "COUPLING grid " << _name << " : " << inx << " of " << nx << " zone x-line(s) and " << iny << " of " << ny
         << " zone y-line(s) in the search box are grid lines\n";
  }
  for (auto& l : _tobstacles) {
    if (l.first > _maxLayer) continue;
    for (auto i : {0, 1}) {
      if ((i == 0 && !_cf.isVert(l.first)) || (i == 1 && !_cf.isHor(l.first))) continue;
      std::map<int, IntRangeSet> tmpranges;
      for (auto& x : ((i == 0) ? xcoords : ycoords)) {
        if ((i == 0 && x >= _bbox.xmin() && x <= _bbox.xmax()) || 
            (i == 1 && x >= _bbox.ymin() && x <= _bbox.ymax())) {
          tmpranges[x].clear();
        }
      }

      for (auto& o : l.second) {
        const int lo = (i == 0) ? o.xmin() : o.ymin();
        const int hi = (i == 0) ? o.xmax() : o.ymax();
        const IntPair rng = (i == 0)
          ? std::make_pair(std::max(o.ymin(), _bbox.ymin() - 1), std::min(o.ymax(), _bbox.ymax()))
          : std::make_pair(std::max(o.xmin(), _bbox.xmin() - 1), std::min(o.xmax(), _bbox.xmax()));
        for (auto it = tmpranges.upper_bound(lo); it != tmpranges.end() && it->first < hi; ++it) {
          insertRange(it->second, rng);
        }
      }
      for (auto& r : tmpranges) {
        invertRange(r.second, i == 0);
      }
      if (i == 0) _hanangridv[l.first] = tmpranges;
      else _hanangridh[l.first] = tmpranges;
    }
  }
  // the search's nodes are kept on this grid: every grid line in the box, as the lines above were chosen
  {
    std::vector<int> gx, gy;
    for (const int x : xcoords) if (x >= _bbox.xmin() && x <= _bbox.xmax()) gx.push_back(x);
    for (const int y : ycoords) if (y >= _bbox.ymin() && y <= _bbox.ymax()) gy.push_back(y);
    _nodes.setGrid(std::move(gx), std::move(gy), _minLayer, _maxLayer);
  }
}

bool Router::centrelineClear(const int z, const Geom::Rect& seg) const
{
  auto it = _ltree.find(z);
  if (it == _ltree.end()) return true;
  Geom::Rects nbrs;
  it->second.search(nbrs, seg);
  for (auto& o : nbrs) {
    if (o.overlaps(seg, true)) return false;
  }
  return true;
}

bool Router::padClear(const int z, const Geom::Rect& p) const
{
  auto it = _ltree.find(z);
  if (it == _ltree.end()) return true;
  Geom::Rects nbrs;
  it->second.search(nbrs, p.bloatby(spacex(z), spacey(z)));
  for (auto o : nbrs) {
    o.expand(-widthy(z)/2, -widthx(z)/2);
    if (o.overlaps(p, true)) return false;
  }
  return true;
}

void Router::fillSameNetGaps(Geom::LayerRects& sol) const
{
  for (auto& l : sol) {
    const int z = l.first;
    if (z < _minLayer || z > _maxLayer || l.second.empty()) continue;
    Geom::Rects net(l.second);
    for (const auto* shapes : {&_sourceshapes, &_targetshapes}) {
      auto it = shapes->find(z);
      if (it != shapes->end()) net.insert(net.end(), it->second.begin(), it->second.end());
    }
    auto it = _samenet.find(z);
    if (it != _samenet.end()) net.insert(net.end(), it->second.begin(), it->second.end());
    Geom::Rects fill;
    const size_t nsol = l.second.size();
    for (size_t i = 0; i < nsol; ++i) {
      const Geom::Rect a = l.second[i];
      for (const auto& b : net) {
        const int x0 = std::max(a.xmin(), b.xmin()), x1 = std::min(a.xmax(), b.xmax());
        const int y0 = std::max(a.ymin(), b.ymin()), y1 = std::min(a.ymax(), b.ymax());
        Geom::Rect g;
        // a bridge must reach a full width into each shape, or it trades the gap for a neck
        const int w = baseWidthX(z);
        auto span = [w](const int lo, const int hi, const int outlo, const int outhi) {
          return std::make_pair(std::max(std::min(lo, hi - w), outlo), std::min(std::max(hi, lo + w), outhi));
        };
        if (y1 > y0 && x1 < x0 && x0 - x1 < drcSpaceX(z)) {
          const auto sy = span(y0, y1, std::min(a.ymin(), b.ymin()), std::max(a.ymax(), b.ymax()));
          g = Geom::Rect(x1, sy.first, x0, sy.second);
        } else if (x1 > x0 && y1 < y0 && y0 - y1 < drcSpaceY(z)) {
          const auto sx = span(x0, x1, std::min(a.xmin(), b.xmin()), std::max(a.xmax(), b.xmax()));
          g = Geom::Rect(sx.first, y1, sx.second, y0);
        } else {
          continue;
        }
        if (std::any_of(net.begin(), net.end(), [&g](const Geom::Rect& r) { return r.contains(g); })) continue;
        if (std::any_of(fill.begin(), fill.end(), [&g](const Geom::Rect& r) { return r.contains(g); })) continue;
        if (padClear(z, g)) fill.push_back(g);
        else COUT_AT(LogLevel::NET) << "SAMENET_GAP " << _name << " layer " << LAYER_NAMES[z] << " : " << g.str() << " : fill blocked\n";
      }
    }
    l.second.insert(l.second.end(), fill.begin(), fill.end());
  }
}

bool Router::applyMinArea(Geom::Rect& r, const int z, const bool vert) const
{
  return extendToLength(r, z, vert, minLength(z, vert));
}

bool Router::extendToLength(Geom::Rect& r, const int z, const bool vert, const int need) const
{
  if (need <= 0) return true;
  const int len = vert ? r.height() : r.width();
  if (len >= need) return true;
  const int deficit = need - len;

  // _ltree obstacles carry spacing plus half a standard wire; a wider shape probes its whole length with the excess
  const int cross  = vert ? r.width() : r.height();
  const int stdw   = vert ? widthy(z) : widthx(z);
  const int margin = std::max(0, (cross - stdw + 1) / 2);
  const int rlo = vert ? r.ymin() : r.xmin();
  const int rhi = vert ? r.ymax() : r.xmax();
  auto legal = [&](const int lo, const int hi) {
    const Geom::Rect seg = vert
      ? Geom::Rect(r.xcenter() - margin, lo, r.xcenter() + margin, hi)
      : Geom::Rect(lo, r.ycenter() - margin, hi, r.ycenter() + margin);
    return centrelineClear(z, seg);
  };

  const int half = deficit / 2;
  const int splits[3][2] = {{half, deficit - half}, {0, deficit}, {deficit, 0}};
  for (const auto& sp : splits) {
    if (!legal(rlo - sp[0], rhi + sp[1])) continue;
    if (vert) r = Geom::Rect(r.xmin(), rlo - sp[0], r.xmax(), rhi + sp[1]);
    else      r = Geom::Rect(rlo - sp[0], r.ymin(), rhi + sp[1], r.ymax());
    return true;
  }
  return false;
}

void Router::enforceMinAreaShapes(Geom::LayerRects& sol) const
{
  for (auto& l : sol) {
    const int z = l.first;
    const long long need = minArea(z);
    if (need <= 0 || l.second.empty()) continue;
    PolySet ps;
    for (const auto& r : l.second) ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    PPolys polys;
    ps.get(polys);
    Geom::Rects grown;
    for (const auto& poly : polys) {
      const long long a = static_cast<long long>(bp::area(poly));
      if (a >= need) continue;
      PolySet one;
      one.insert(poly);
      PRects prects;
      get_max_rectangles(prects, one);
      if (prects.size() != 1) {
        COUT_AT(LogLevel::NET) << "MINAREA " << _name << " layer " << LAYER_NAMES[z]
             << " : shape area=" << a << " need=" << need
             << " : not a single rectangle, left alone\n";
        continue;
      }
      const Geom::Rect pad(bp::xl(prects[0]), bp::yl(prects[0]),
                           bp::xh(prects[0]), bp::yh(prects[0]));
      bool done = false;
      for (const bool vert : {_cf.isVert(z), !_cf.isVert(z)}) {
        const int cross = vert ? pad.width() : pad.height();
        if (cross <= 0) continue;
        Geom::Rect g(pad);
        if (extendToLength(g, z, vert, static_cast<int>((need + cross - 1) / cross))) {
          COUT_AT(LogLevel::NET) << "MINAREA " << _name << " layer " << LAYER_NAMES[z]
               << " : pad " << pad.str() << " area=" << a
               << " grown to " << g.str() << " area="
               << (1LL * g.width() * g.height()) << '\n';
          grown.push_back(g);
          done = true;
          break;
        }
      }
      if (!done) {
        COUT_AT(LogLevel::NET) << "MINAREA " << _name << " layer " << LAYER_NAMES[z]
             << " : pad " << pad.str() << " area=" << a << " need=" << need
             << " : no legal extension\n";
      }
    }
    for (auto& g : grown) l.second.push_back(g);
  }
}

void Router::buildSol(Geom::LayerRects& sol)
{
  _sollen = 0;
  if (!_sol) return;
  const Node* n = _sol;
  std::set<const Node*> seen;   // a cycle here would allocate until the OOM killer
  // the previous via when it ends where this one starts: stacked pads of two sizes form a notched cross
  const Node* stackAt{nullptr};
  int stackZ{-1};
  Geom::Rect stackPad;
  auto addVia = [&](const Via& v, const Node* at, const int from) {
    v.addShapes(sol);
    if (stackAt && stackAt->x() == at->x() && stackAt->y() == at->y() && stackZ == from) {
      const Geom::Rect& p = (from == v.l()) ? v.lpad() : v.upad();
      if (!p.contains(stackPad) && !stackPad.contains(p)) {
        Geom::Rect g(p);
        g.merge(stackPad);
        if (padClear(from, g)) sol[from].push_back(g);
      }
    }
    const int to = (from == v.l()) ? v.u() : v.l();
    stackAt = at;
    stackZ = to;
    stackPad = (to == v.l()) ? v.lpad() : v.upad();
  };
  while (n) {
    if (!seen.insert(n).second) {
      CERR << "ERROR: cycle in the solution path at " << n->x() << ',' << n->y()
           << ',' << n->z() << " for " << _name << "; truncating\n";
      break;
    }
    auto parent = n->parent();
    if (parent) {
      if (parent->z() == n->z()) {
        const bool vert = (n->x() == parent->x());
        while (true) {
          auto p = parent->parent();
          const bool pv = (p ? p->x() == parent->x() : !vert);
          if (p && p->z() == parent->z() && pv == vert) {
            parent = p;
          } else {
            break;
          }
        }
        auto hwx1 = (n->hwx() == 0 ? widthx(n->z())/2 : n->hwx());
        auto hwx2 = (n->hwx() == 0 ? (widthx(n->z()) - hwx1) : n->hwx());
        auto hwy1 = (n->hwy() == 0 ? widthy(n->z())/2 : n->hwy());
        auto hwy2 = (n->hwy() == 0 ? (widthy(n->z()) - hwy1) : n->hwy());
        auto extnx1 = hwx1;
        auto extnx2 = hwx2;
        auto extny1 = hwy1;
        auto extny2 = hwy2;
        if (n->y() > parent->y()) {
          extnx1 = hwy1;
          extnx2 = hwy2;
          if (isTarget(n)) extny2 = 0;
          else {
            auto it = _endextnymax.find(n);
            if (it != _endextnymax.end()) extny2 = it->second;
          }
          if (isSource(parent)) extny1 = 0;
          else {
            auto it = _endextnymin.find(parent);
            if (it != _endextnymin.end()) extny1 = it->second;
          }
        } else if (n->y() < parent->y()) {
          extnx1 = hwy1;
          extnx2 = hwy2;
          if (isSource(parent)) extny2 = 0;
          else {
            auto it = _endextnymax.find(parent);
            if (it != _endextnymax.end()) extny2 = it->second;
          }
          if (isTarget(n)) extny1 = 0;
          else {
            auto it = _endextnymin.find(n);
            if (it != _endextnymin.end()) extny1 = it->second;
          }
        }
        if (n->x() > parent->x()) {
          extny1 = hwx1;
          extny2 = hwx2;
          if (isTarget(n)) extnx2 = 0;
          else {
            auto it = _endextnxmax.find(n);
            if (it != _endextnxmax.end()) extnx2 = it->second;
          }
          if (isSource(parent)) extnx1 = 0;
          else {
            auto it = _endextnxmin.find(parent);
            if (it != _endextnxmin.end()) extnx1 = it->second;
          }
        } else if (n->x() < parent->x()) {
          extny1 = hwx1;
          extny2 = hwx2;
          if (isSource(parent)) extnx2 = 0;
          else {
            auto it = _endextnxmax.find(parent);
            if (it != _endextnxmax.end()) extnx2 = it->second;
          }
          if (isTarget(n)) extnx1 = 0;
          else {
            auto it = _endextnxmin.find(n);
            if (it != _endextnxmin.end()) extnx1 = it->second;
          }
        }
        _sollen += std::abs(n->x() - parent->x()) + std::abs(n->y() - parent->y());
        Geom::Rect run = Geom::Rect(n->x(), n->y(), parent->x(), parent->y()).bloatby(extnx1, extny1, extnx2, extny2);
        if (minArea(n->z()) > 0 && !applyMinArea(run, n->z(), n->x() == parent->x()))
          COUT_AT(LogLevel::NET) << "MINAREA " << _name << " layer " << LAYER_NAMES[n->z()] << " : " << run.str() << " : no legal extension\n";
        sol[n->z()].push_back(run);
        stackAt = nullptr;
#if DEBUG
        COUT << "sol : " << n->z() << ' ' << sol[n->z()].back().str() << ' ' << n->x() << ' ' << n->y() << ' ' << parent->x() << ' ' << parent->y() << '\n';
#endif
      } else {
        if (parent->z() > n->z() && parent->dnVia()) {
          addVia(*parent->dnVia(), n, n->z());
        } else if (parent->z() < n->z() && parent->upVia()) {
          addVia(*parent->upVia(), n, n->z());
        } else {
          if (parent->z() < n->z()) {
            if (!_dnVias[n->z()].empty()) {
              Via v(*(_dnVias[n->z()][0]), Geom::Point(n->x(), n->y()));
              addVia(v, n, n->z());
            }
          } else if (parent->z() > n->z()) {
            if (!_upVias[n->z()].empty()) {
              Via v(*(_upVias[n->z()][0]), Geom::Point(n->x(), n->y()));
              addVia(v, n, n->z());
            }
          }
        }
      }
    }
    n = parent;
  }
  enforceMinAreaShapes(sol);
  fillSameNetGaps(sol);
}

bool Router::patternRun(const int x, const int y, const int z, const bool vert, const int to) const
{
  const int from = vert ? y : x;
  if (to == from) return true;
  // The run has to sit on a track this layer actually has. A pattern waypoint can
  // come from a different layer's grid -- an L corner is the target's coordinate,
  // a Z midpoint is drawn from the layer the other run uses -- and snap() reports
  // a layer whose grid is empty as reaching the block boundary, so a run placed
  // off-grid would be checked against nothing.
  const auto& grid = vert ? _hanangridv[z] : _hanangridh[z];
  if (grid.find(vert ? x : y) == grid.end()) return false;
  const Node probe(x, y, z);
  const int reach = snap(&probe, vert, to > from);
  return (to > from) ? (reach >= to) : (reach <= to);
}

bool Router::patternVias(const int x, const int y, int zf, const int zt, std::vector<PatWp>& w,
    ViaCache& vc) const
{
  while (zf != zt) {
    const bool up = (zt > zf);
    if (up ? (zf >= _maxLayer) : (zf <= _minLayer)) return false;
    // isViaValid builds a Via and hits the R-tree, which is far too expensive to
    // repeat for every shape and layer pair that probes the same spot.
    const auto key = std::make_tuple(x, y, zf, up);
    auto it = vc.find(key);
    if (it == vc.end()) {
      const Node probe(x, y, zf);
      const Via* v = isViaValid(&probe, up);
      it = vc.emplace(key, v != nullptr).first;
      delete v;   // only probing; the winner re-queries when it materialises
    }
    if (!it->second) return false;
    zf += up ? 1 : -1;
    w.push_back({x, y, zf, true});
  }
  return true;
}

CostType Router::patternCost(const std::vector<PatWp>& w) const
{
  if (w.size() < 2) return 0;
  std::vector<Node*> tmp;         // Node's ctor/dtor are private to Router
  tmp.reserve(w.size());
  for (size_t i = 0; i < w.size(); ++i) {
    tmp.push_back(new Node(w[i].x, w[i].y, w[i].z, 0, 0, i ? tmp[i - 1] : nullptr));
  }
  CostType c{0};
  for (size_t i = 1; i < tmp.size(); ++i) c += _cf.deltaCost(*tmp[i], *tmp[i - 1]);
  for (auto* n : tmp) delete n;
  return c;
}

bool Router::patternRoute()
{
  if (_sources.empty() || _targets.empty()) return false;
  std::vector<int> hl, vl;
  for (int z = _minLayer; z <= _maxLayer; ++z) {
    if (_cf.hcost(z) < COST_MAX) hl.push_back(z);
    if (_cf.vcost(z) < COST_MAX) vl.push_back(z);
  }
  if (hl.empty() || vl.empty()) return false;

  ViaCache vc;                    // shared across every shape tried this call
  auto push = [](std::vector<PatWp>& w, const int x, const int y, const int z) {
    if (w.empty() || w.back().x != x || w.back().y != y || w.back().z != z) w.push_back({x, y, z, false});
  };

  auto buildL = [&](const Node* s, const Node* t, const bool xfirst, const int za, const int zb,
                    std::vector<PatWp>& w) -> bool {
    w.clear();
    w.push_back({s->x(), s->y(), s->z(), false});
    int cx = s->x(), cy = s->y();
    if (!patternVias(cx, cy, s->z(), za, w, vc)) return false;
    if (!patternRun(cx, cy, za, !xfirst, xfirst ? t->x() : t->y())) return false;
    if (xfirst) cx = t->x(); else cy = t->y();
    push(w, cx, cy, za);
    if (!patternVias(cx, cy, za, zb, w, vc)) return false;
    if (!patternRun(cx, cy, zb, xfirst, xfirst ? t->y() : t->x())) return false;
    if (xfirst) cy = t->y(); else cx = t->x();
    push(w, cx, cy, zb);
    if (!patternVias(cx, cy, zb, t->z(), w, vc)) return false;
    return w.back().x == t->x() && w.back().y == t->y() && w.back().z == t->z();
  };

  auto buildZ = [&](const Node* s, const Node* t, const bool xfirst, const int za, const int zb,
                    const int mid, std::vector<PatWp>& w) -> bool {
    w.clear();
    w.push_back({s->x(), s->y(), s->z(), false});
    int cx = s->x(), cy = s->y();
    if (!patternVias(cx, cy, s->z(), za, w, vc)) return false;
    if (!patternRun(cx, cy, za, !xfirst, mid)) return false;
    if (xfirst) cx = mid; else cy = mid;
    push(w, cx, cy, za);
    if (!patternVias(cx, cy, za, zb, w, vc)) return false;
    if (!patternRun(cx, cy, zb, xfirst, xfirst ? t->y() : t->x())) return false;
    if (xfirst) cy = t->y(); else cx = t->x();
    push(w, cx, cy, zb);
    if (!patternVias(cx, cy, zb, za, w, vc)) return false;
    if (!patternRun(cx, cy, za, !xfirst, xfirst ? t->x() : t->y())) return false;
    if (xfirst) cx = t->x(); else cy = t->y();
    push(w, cx, cy, za);
    if (!patternVias(cx, cy, za, t->z(), w, vc)) return false;
    return w.back().x == t->x() && w.back().y == t->y() && w.back().z == t->z();
  };

  std::vector<PatWp> w, best;
  CostType bestcost{CostTypeMax}, bestlb{CostTypeMax};
  const Node* bests{nullptr};
  const Node* bestt{nullptr};

  std::vector<std::pair<CostType, std::pair<const Node*, const Node*>>> pairs;
  pairs.reserve(_sources.size() * _targets.size());
  // deltaCost takes two points of one layer as joined on it, however dear it is, so a wire there would pass as
  // optimal. With preferred_layers the layers' costs are to decide: only a bound over all layers will do.
  const bool allLayers = !_preflayers.empty();
  for (auto* s : _sources) {
    for (auto* t : _targets) {
      const CostType lb = allLayers ? _cf.admissibleBound(*s, *t)
                        : _useWidePatternBound ? _cf.patternLowerBound(*s, *t) : _cf.deltaCost(*s, *t);
      pairs.emplace_back(lb, std::make_pair(s, t));
    }
  }
  std::sort(pairs.begin(), pairs.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  if (pairs.size() > PATTERN_PAIRS) pairs.resize(PATTERN_PAIRS);
  {
    for (auto& pr : pairs) {
      const CostType lb = pr.first;
      const Node* s = pr.second.first;
      const Node* t = pr.second.second;
      if (lb >= bestcost) break;              // sorted: nothing later can win
      auto keep = [&]() {
        if (w.size() < 2 || !s->alongEscAxis(w[1].x, w[1].y, w[1].z)
            || !t->alongEscAxis(w[w.size() - 2].x, w[w.size() - 2].y, w[w.size() - 2].z)) return;
        if (patternViasCrowd(w)) return;
        const CostType c = patternCost(w);
        if (getenv("HANAN_DEBUG_PATTERN")) {
          CERR << "DEBUGPATTERN candidate s=(" << s->x() << ',' << s->y() << ',' << s->z()
               << ") t=(" << t->x() << ',' << t->y() << ',' << t->z() << ") lb=" << lb
               << " cost=" << c << " waypoints:";
          for (auto& wp : w) CERR << " (" << wp.x << ',' << wp.y << ',' << wp.z << ')';
          CERR << (c < bestcost ? "  <-- new best\n" : "\n");
        }
        if (c < bestcost) {
          bestcost = c; best = w; bests = s; bestt = t;
          // threshold uses deltaCost: patternLowerBound may be unreachable
          bestlb = allLayers ? lb : _cf.deltaCost(*s, *t);
        }
      };
      for (const bool xfirst : {true, false}) {
        const auto& first  = xfirst ? hl : vl;
        const auto& second = xfirst ? vl : hl;
        for (const int za : first) {
          if (bestcost <= lb) break;              // already at the bound, nothing to gain
          for (const int zb : second) {
            if (buildL(s, t, xfirst, za, zb, w)) keep();
            if (bestcost <= lb) break;
          }
        }
      }
      if (bestcost <= lb) continue;               // an L already hit the bound
      for (const bool xfirst : {true, false}) {
        const auto& first  = xfirst ? hl : vl;
        const auto& second = xfirst ? vl : hl;
        const int lo = std::min(xfirst ? s->x() : s->y(), xfirst ? t->x() : t->y());
        const int hi = std::max(xfirst ? s->x() : s->y(), xfirst ? t->x() : t->y());
        for (const int za : first) {
          for (const int zb : second) {
            const auto& g = xfirst ? _hanangridv[zb] : _hanangridh[zb];
            int tried = 0;
            for (auto it = g.upper_bound(lo); it != g.end() && it->first < hi && tried < PATTERN_MIDS; ++it, ++tried) {
              if (buildZ(s, t, xfirst, za, zb, it->first, w)) keep();
              if (bestcost <= lb) break;
            }
          }
        }
      }
    }
  }

  if (!bests || bestcost > bestlb) return false;   // not provably optimal: let A* run

  // createNode hands back the node already at a coordinate, so a pattern that
  // returns to a waypoint it has used -- a Z whose runs collapse to nothing goes
  // up a via and straight back down at the same point -- would make that node its
  // own ancestor. buildSol walks parents, so the cycle never ends. Reject the
  // pattern and let A* route the wire.
  const Node* prev = bests;
  std::set<const Node*> onpath{bests};
  for (size_t i = 1; i < best.size(); ++i) {
    Node* cur = createNode(best[i].x, best[i].y, best[i].z, prev);
    if (!cur) return false;
    if (!onpath.insert(cur).second) {
      if (verboseAt(LogLevel::ELEMENT))
        COUT << "pattern path revisits a node at " << cur->x() << ',' << cur->y()
             << ',' << cur->z() << " : falling back to A* for " << _name << '\n';
      return false;
    }
    cur->setParent(prev);
    if (best[i].z != prev->z()) {
      const Via* v = isViaValid(prev, best[i].z > prev->z());
      if (!v) return false;
      Node* p = const_cast<Node*>(prev);
      if (best[i].z > prev->z()) p->upVia(v); else p->dnVia(v);
    }
    evalFCost(cur);
    prev = cur;
  }
  _sol = const_cast<Node*>(prev);
  return _sol == bestt;
}

namespace {
// extent of the corridor walls; the search box must cover them
Geom::Rect keepoutExtent(const LayerPolySet& ptobstaclesNoHole)
{
  Geom::Rect r;
  for (auto& l : ptobstaclesNoHole) {
    PRect b;
    if (extents(b, l.second)) {
      r.merge(bp::xl(b), bp::yl(b), bp::xh(b), bp::yh(b));
    }
  }
  return r;
}
}  // namespace

Geom::LayerRects Router::findSol()
{
  TIME_M();
  COUT_AT(LogLevel::NET) << "routing : " << _name << '\n';
  _lastSolFound = false;                // not the last search's answer, whichever way this one ends
  _relaxSrcViaEscape = false;
  _relaxTgtViaEscape = false;
  static std::string debugplot{getenv("HANAN_DEBUG_WIRE") ? getenv("HANAN_DEBUG_WIRE") : ""};
  if (!debugplot.empty() && debugplot == _name) {
    COUT << "debug plot enabled for wire : " << debugplot << '\n';
  }
  Geom::LayerRects sol;
  if (pastDeadline()) {                 // -deadline: no new search; the wire is left open
    COUT_AT(LogLevel::NET) << "deadline reached; not routing " << _name << '\n';
    return sol;
  }
  if (!_sources.empty() && !_targets.empty()) {
    size_t minExpansions{1000000};
    // Pass 2, only when the passes before it ran out of expansions (rather than out of grid): the same search over a grid
    // thinned to COARSE_PITCH percent of a pitch where it is denser, so the same budget reaches further.
    static const char* const coarseEnv = getenv("HANAN_COARSE");   // another percentage, 0: no such pass
    static const int coarse = coarseEnv ? std::atoi(coarseEnv) : COARSE_PITCH;
    struct Restore { int& v; const int old; ~Restore() { v = old; } } restorePrune{_gridprune, _gridprune};
    if (_fineGrid) _gridprune = 0;
    // Pass 3, -fullgridretry: a thinned grid that offers no way does not prove that there is none, so what the passes
    // before it ran out of grid for (not out of expansions) is searched on the full grid.
    const bool lastFull = _fullGridRetry && _gridprune > 0;
    bool budgetFail = false, gridFail = false;      // gridFail: pass 0 proved the thinned grid has no way
    for (auto attempt : {0, 1, 2, 3}) {
      if (attempt == 3) {
        if (!lastFull || budgetFail) break;
        _gridprune = 0;
      } else if (gridFail) {
        continue;
      }
      if (attempt == 2) {
        if (!budgetFail || coarse <= _gridprune || (_trialSearch && !getenv("HANAN_TRIAL_COARSE"))) {
          if (lastFull) continue;
          break;
        }
        _gridprune = coarse;
      }
      if (_targets.size() < _sources.size()) {
        std::swap(_sources,_targets);
        ++_tgen;
        std::swap(_sourceshapes,_targetshapes);
        std::swap(_psources,_ptargets);
        // the moved nodes still carry their old role's costs
        for (auto* t : _targets) { t->setFCost(-1); t->setTCost(0); t->setTgt(true); }
        for (auto* s : _sources) {
          s->setFCost(s->pen());
          s->setTCost(-1);
          s->setTgt(_targets.count(s) > 0);
        }
      }
      if (attempt >= 1) {
        // retry in the reverse direction with fresh state : intermediate nodes
        // from attempt 0 carry costs measured from the old sources
        std::swap(_sourceshapes,_targetshapes);
        std::swap(_psources,_ptargets);
        _sources.clear();
        _targets.clear();
        ++_tgen;
        flushNodes();
        createSourceTargetNodes();
      }
      COUT_AT(LogLevel::NET) << "num src : " << _sources.size() << " tgt : " << _targets.size() << std::endl;
      if (verboseLog()) {
        for (auto& s : _sources) {
          s->print("source : ");
        }
        for (auto& t : _targets) {
          t->print("targets : ");
        }
      }
      for (auto& s : _sources) {
        _bbox.merge(s->x(), s->y(), s->x(), s->y());
#if DEBUG
        s->print("src : ");
#endif
      }
      for (auto& t : _targets) {
        _bbox.merge(t->x(), t->y(), t->x(), t->y());
#if DEBUG
        t->print("tgt : ");
#endif
      }

      //for (auto& l : _tobstacles) {
      //  for (auto& o : l.second) {
      //    _bbox.merge(o.xmin(), o.ymin(), o.xmax(), o.ymax());
      //  }
      //}
      _bbox.merge(keepoutExtent(_ptobstaclesNoHole));
      _bbox.expand(_bbox.width() / 2, _bbox.height() / 2);

      /*for (auto& l : _tobstacles) {
        COUT << "layer before : " << l.first << '\n';
        for (auto& o : l.second) {
        COUT << "o : " << o.str() << '\n';
        }
        }*/
      // merge _pobstacles and _ptobstacles
      if (attempt == 0) {
          for (auto &l : _pobstacles) {
              _ptobstacles[l.first] |= l.second;
          }
              }
//#if DEBUG
//#else
//      if (!debugplot.empty() && (debugplot == "1" || debugplot == _name)) 
//#endif
        //writeSTO();
      /*for (auto& l : _tobstacles) {
        COUT << "layer after : " << l.first << '\n';
        for (auto& o : l.second) {
        COUT << "o : " << o.str() << '\n';
        }
        }*/
      const Geom::Rect pregridbbox = _bbox;
      generateHananGrid();
      if (pruneDeadEscapes()) {
        // those points contributed a Hanan line each in x and in y, and the grid
        // is their product; rebuilding from the same bbox drops them
        _bbox = pregridbbox;
        generateHananGrid();
      }
      for (auto& s : _sources) {
        evalTCost(s);
        if (!s->closed()) insertToPQ(s);
      }
      _exploredEdges.clear();
      // the explored-edge trail exists purely to be drawn in a debug LEF; when no
      // one is going to read it, recording it is 6 ints per expansion for nothing
#if DEBUG
      const bool tracing = true;
#else
      const bool tracing = _dumpOpenNets || _debugplot
        || (!debugplot.empty() && (debugplot == "1" || debugplot == _name));
#endif
      if (tracing)
        writeLEF("ATTEMPT_" + std::to_string(_attemptno) + (attempt ? "_1" : "_0"));

#if DEBUG
      for (unsigned l = 0; l < _hanangridh.size(); ++l) {
        COUT << "layerh : " << l << '\n';
        for (auto& pos : _hanangridh[l]) {
          COUT << "pos : " << pos.first << " : ";
          for (auto& r : pos.second) {
            COUT << "[" << r.first << ',' << r.second << "] ";
          }
          COUT << '\n';
        }
      }
      for (unsigned l = 0; l < _hanangridv.size(); ++l) {
        COUT << "layerv : " << l << '\n';
        for (auto& pos : _hanangridv[l]) {
          COUT << "pos : " << pos.first << " : ";
          for (auto& r : pos.second) {
            COUT << "[" << r.first << ',' << r.second << "] ";
          }
          COUT << '\n';
        }
      }
#endif

      // A* is deterministic: an identical problem that already failed will fail
      // again, so there is nothing to learn from running it. The guide makes the
      // cost function depend on state the key does not cover, so skip memoising
      // a guided search rather than risk it.
      const bool memoise = !hasGuide();
      const unsigned long long key = memoise ? searchKey(attempt) : 0;
      // The reachability sweep is far cheaper than letting A* exhaust the space
      // to reach the same answer, and on a congested block it proves a quarter
      // of all searches disconnected on first sight -- so it runs for every one.
      bool connected = escapesConnected();
      const int side = std::max(pregridbbox.width(), pregridbbox.height());
      if (!connected && std::min(pregridbbox.width(), pregridbbox.height()) < side / 2) {
        // a window squeezed to a strip is walled off by any shape crossing it: widen it to a square once
        _bbox = pregridbbox;
        _bbox.expand((side - pregridbbox.width()) / 2, (side - pregridbbox.height()) / 2);
        generateHananGrid();
        connected = escapesConnected();
        COUT_AT(LogLevel::NET) << "search window widened to a square for " << _name << " in pass " << attempt
             << (connected ? " : a target is reachable\n" : " : still no target reachable\n");
      }
      if (!connected) {
        failWhere("unreachable", attempt);
        ++_memoHits;
        COUT_AT(LogLevel::NET) << "search skipped for " << _name << " in pass " << attempt
             << " : no target is reachable from any source"
             << (attempt == 0 ? "; the reverse pass cannot differ, wire is open" : "") << '\n';
        if (memoise) _failedSearches.insert(key);
        clearPQ();
        _hanangridv.clear();
        _hanangridh.clear();
        _expansions = 0;
        if (lastFull) { gridFail = true; budgetFail = false; continue; }
        break;
      }
      if (memoise && _failedSearches.count(key)) {
        ++_memoHits;
        COUT_AT(LogLevel::NET) << "search skipped for " << _name << " in pass " << attempt
             << " : identical problem already failed\n";
        budgetFail = _budgetSearches.count(key) > 0;
        clearPQ();
        _hanangridv.clear();
        _hanangridh.clear();
        _expansions = 0;
        // it failed by draining its region: what followed then follows now
        const auto drained = (attempt == 0) ? _drainedSearches.find(key) : _drainedSearches.end();
        if (drained != _drainedSearches.end()) {
          minExpansions = std::min(minExpansions, drained->second);
          COUT_AT(LogLevel::NET) << "search skipped for " << _name << " in pass 1 : pass 0 exhausted its region without reaching a target; the reverse pass cannot differ\n";
          if (lastFull) { gridFail = true; budgetFail = false; continue; }
          break;
        }
        continue;
      }
      std::vector<unsigned> layerExpansions(_maxLayer + 1, 0);
      const bool patterned = !_noPattern && patternRoute();
      if (patterned) {
        COUT_AT(LogLevel::NET) << "sol found with pattern! cost " << _sol->fcost() << " for " << _name << std::endl;
      }
      bool exhausted = false;   // queue ran dry (vs. the expansion budget)
      static const char* const probeEnv = getenv("HANAN_PROBE");
      static const bool probeOn = !probeEnv || std::string(probeEnv) != "0";
      static const bool probeCheck = probeEnv && std::string(probeEnv) == "check";
      bool boxedIn = false;     // the targets cannot be reached: the reverse pass will say so at once
      while (!patterned) {
        Node* t = popPQ();
        if (!t) { exhausted = true; break; }
        if (isTarget(t)) {
          _sol = t;
          COUT_AT(LogLevel::NET) << "sol found with " << _expansions << " expansions! cost " << t->fcost() << " for " << _name << std::endl;
          if (verboseAt(LogLevel::TRACE))
          for (unsigned i = 0; i < layerExpansions.size(); ++i) {
            COUT << "\texpanded : " << i << ' ' << layerExpansions[i] << '\n';
          }
          break;
        }
        ++layerExpansions[t->z()];
        if (tracing) {
          if (auto parent = t->parent()) {
            _exploredEdges.push_back({t->x(), t->y(), t->z(), parent->x(), parent->y(), parent->z()});
          }
        }
        expandNode(t);
        ++_expansions;
        ++_moduleExpansions;
        if (_expansions >= _maxExpansions) break;
        if (probeOn && attempt == 0 && _expansions == PROBE_AFTER && targetsBoxedIn()) {
          boxedIn = true;
          COUT_AT(LogLevel::NET) << "targets boxed in for " << _name << " : pass 0 stopped after " << _expansions << " expansions\n";
          if (!probeCheck) break;
        }
        if ((_expansions & 1023) == 0 && pastDeadline()) break;
      }
      if (probeCheck && boxedIn) COUT << "PROBECHECK " << (_sol ? "WRONG" : "ok") << " saved=" << _expansions - PROBE_AFTER << ' ' << _name << '\n';
      if (!_sol) {
        failWhere(boxedIn ? "boxed" : exhausted ? "exhausted" : (_expansions >= _maxExpansions ? "budget" : "deadline"), attempt);
        if (memoise) _failedSearches.insert(key);
        budgetFail = !boxedIn && _expansions >= _maxExpansions;
        if (budgetFail && memoise) _budgetSearches.insert(key);
        COUT_AT(LogLevel::NET) << "search failed in pass " << attempt << " for " << _name << " after " << _expansions << " expansions!\n";
        if (verboseAt(LogLevel::TRACE))
        for (unsigned i = 0; i < layerExpansions.size(); ++i) {
          COUT << "\texpanded : " << i << ' ' << layerExpansions[i] << '\n';
        }
#if DEBUG
#else
        if (!debugplot.empty() && (debugplot == "1" || debugplot == _name || _debugplot))
#endif
          writeLEF("ATTEMPT_" + std::to_string(_attemptno) + (attempt ? "_1" : "_0"));
      }
      minExpansions = std::min(minExpansions, _expansions);
      const bool sourceBoxedIn = !_sol && !patterned && exhausted && attempt == 0;
      if (sourceBoxedIn && memoise) _drainedSearches[key] = _expansions;
      clearPQ();
      _hanangridv.clear();
      _hanangridh.clear();
      _expansions = 0;
      if (attempt == 3) COUT_AT(LogLevel::NET) << "full grid pass " << (_sol ? "found a path" : "failed") << " for " << _name << '\n';
      if (attempt == 2) COUT_AT(LogLevel::NET) << "coarse grid pass " << (_sol ? "found a path" : "failed") << " for " << _name << '\n';
      if (_sol) break;
      // undirected grid: a drained forward pass proves the reverse pass futile
      if (sourceBoxedIn) {
        COUT_AT(LogLevel::NET) << "search skipped for " << _name << " in pass 1 : pass 0 exhausted its region without reaching a target; the reverse pass cannot differ\n";
        if (lastFull) { gridFail = true; budgetFail = false; continue; }
        break;
      }
    }
    if (!_sol && _usepinwidth && minExpansions < 1000) {
      _bbox.expand(_bbox.width(), _bbox.height());
      COUT_AT(LogLevel::NET) << "retrying " << _name << " with pin width escape\n";
#if DEBUG
#else
      if (!debugplot.empty() && (debugplot == "1" || debugplot == _name || _debugplot))
#endif
        writeLEF("ATTEMPT_" + std::to_string(_attemptno) + "_2");
      auto savedNdrWidthx = _ndrwidthx;
      auto savedNdrWidthy = _ndrwidthy;
      for (auto src : {true, false}) {
        for (auto& l : (src ? _sourceshapes : _targetshapes)) {
          auto z = l.first;
          if (z < 0 || z >= static_cast<int>(_ndrwidthx.size())) continue;
          for (auto& r : l.second) {
            if (_cf.isVert(z)) {
              auto cur = (_ndrwidthy[z] != INT_MAX ? _ndrwidthy[z] : _widthy[z]);
              _ndrwidthy[z] = std::min(cur, r.width());
            }
            if (_cf.isHor(z)) {
              auto cur = (_ndrwidthx[z] != INT_MAX ? _ndrwidthx[z] : _widthx[z]);
              _ndrwidthx[z] = std::min(cur, r.height());
            }
          }
        }
      }
      _sources.clear();
      _targets.clear();
      ++_tgen;
      flushNodes();
      _bbox = Geom::Rect();
      createSourceTargetNodes();
      for (auto& s : _sources) _bbox.merge(s->x(), s->y(), s->x(), s->y());
      for (auto& t : _targets) _bbox.merge(t->x(), t->y(), t->x(), t->y());
      _bbox.merge(keepoutExtent(_ptobstaclesNoHole));
      _bbox.expand(_bbox.width() / 2, _bbox.height() / 2);
      generateHananGrid();
      for (auto& s : _sources) {
        evalTCost(s);
        if (!s->closed()) insertToPQ(s);
      }
      std::vector<unsigned> escLayerExpansions(_maxLayer + 1, 0);
      for (;;) {
        Node* t = popPQ();
        if (!t) break;
        if (isTarget(t)) {
          _sol = t;
          COUT_AT(LogLevel::NET) << "sol found with pin width for " << _name << " after " << _expansions << " expansions!\n";
          if (verboseAt(LogLevel::TRACE))
          for (unsigned i = 0; i < escLayerExpansions.size(); ++i) {
            COUT << "\texpanded : " << i << ' ' << escLayerExpansions[i] << '\n';
          }
          break;
        }
        ++escLayerExpansions[t->z()];
        expandNode(t);
        ++_expansions;
        ++_moduleExpansions;
        if (_expansions >= _maxExpansions) break;
        if ((_expansions & 1023) == 0 && pastDeadline()) break;
      }
      if (!_sol) {
        COUT_AT(LogLevel::NET) << "pin width also failed for " << _name << " after " << _expansions << " expansions!\n";
      }
      clearPQ();
      _hanangridv.clear();
      _hanangridh.clear();
      _expansions = 0;
      if (_sol) buildSol(sol);
      _ndrwidthx = savedNdrWidthx;
      _ndrwidthy = savedNdrWidthy;
    } else if (_sol) {
      buildSol(sol);
    }
    if (!_sol && _relaxViaEscape) {
      for (auto stage : {0, 1}) {
        if (stage == 0) {
          _relaxSrcViaEscape = true;
          COUT_AT(LogLevel::NET) << "retrying " << _name << " with via escape relaxed at source (min spacing "
               << MIN_ESCAPE_SPACE << ")\n";
        } else {
          _relaxTgtViaEscape = true;
          COUT_AT(LogLevel::NET) << "via escape relaxed at source failed for " << _name
               << ", also relaxing at target\n";
        }
        _sources.clear();
        _targets.clear();
        ++_tgen;
        flushNodes();
        _bbox = Geom::Rect();
        createSourceTargetNodes();
        for (auto& s : _sources) _bbox.merge(s->x(), s->y(), s->x(), s->y());
        for (auto& t : _targets) _bbox.merge(t->x(), t->y(), t->x(), t->y());
        _bbox.merge(keepoutExtent(_ptobstaclesNoHole));
        _bbox.expand(_bbox.width() / 2, _bbox.height() / 2);
        generateHananGrid();
        for (auto& s : _sources) {
          evalTCost(s);
          if (!s->closed()) insertToPQ(s);
        }
        std::vector<unsigned> relaxLayerExpansions(_maxLayer + 1, 0);
        for (;;) {
          Node* t = popPQ();
          if (!t) break;
          if (isTarget(t)) {
            _sol = t;
            COUT_AT(LogLevel::NET) << "sol found with via escape relaxed for " << _name << " after " << _expansions << " expansions!\n";
            if (verboseAt(LogLevel::TRACE))
            for (unsigned i = 0; i < relaxLayerExpansions.size(); ++i) {
              COUT << "\texpanded : " << i << ' ' << relaxLayerExpansions[i] << '\n';
            }
            break;
          }
          ++relaxLayerExpansions[t->z()];
          expandNode(t);
          ++_expansions;
          ++_moduleExpansions;
          if (_expansions >= _maxExpansions) break;
        if ((_expansions & 1023) == 0 && pastDeadline()) break;
        }
        if (!_sol) {
          COUT_AT(LogLevel::NET) << "via escape relax stage failed for " << _name << " after " << _expansions << " expansions!\n";
          if (verboseAt(LogLevel::TRACE))
          for (unsigned i = 0; i < relaxLayerExpansions.size(); ++i) {
            COUT << "\texpanded : " << i << ' ' << relaxLayerExpansions[i] << '\n';
          }
        }
        clearPQ();
        _hanangridv.clear();
        _hanangridh.clear();
        _expansions = 0;
        if (_sol) break;
      }
      if (_sol) {
        buildSol(sol);
      } else {
        COUT_AT(LogLevel::NET) << "via escape relaxed at source and target still failed for " << _name << "!\n";
      }
      _relaxSrcViaEscape = false;
      _relaxTgtViaEscape = false;
    }
    if (!_sol) {
      COUT_AT(LogLevel::NET) << "sol not found for " << _name << "!\n";
    }
  } else {
    COUT << "source or target empty! " << _sources.empty() << ' ' << _targets.empty() << '\n';
  }
#if DEBUG
#else
  if (!debugplot.empty() && (debugplot == "1" || debugplot == _name))
#endif
  {
    plot();
    if (verboseAt(LogLevel::ELEMENT)) printSol();   // the dump files are the product; the log copy is per-element
    writeLEF("SOL", &sol);
  }
  _lastSolFound = (_sol != nullptr);
  clearSourceTargets();
  return sol;
}

void Router::printSol() const
{
  for (auto& s : _sources) {
    s->print("source : ");
  }
  for (auto& t : _targets) {
    t->print("targets : ");
  }
  for (auto& l : _tobstacles) {
    for (auto& o : l.second) {
      COUT << "obs : " << o.str() << ' ' << l.first << '\n';
    }
  }
  if (_sol) {
    const Node* n = _sol;
    while (n) {
      n->print("sol");
      n = n->parent();
    }
  }
}


void Router::plot() const
{
  std::ofstream ofs(_name + "_route.gplt");
  if (ofs.is_open()) {
    COUT << "plotting route to " << _name << "_route.gplt\n";
    ofs << "unset key\n";
    unsigned cnt{1};
    for (auto& l : _tobstacles) {
      const auto& color = LAYER_COLORS[l.first % LAYER_COLORS.size()];
      for (auto& b : l.second) {
        if (b.valid() && b.width() && b.height()) {
          ofs << "set object " << cnt++ << " rect from ";
          ofs << b.xmin() << "," << b.ymin() << " to " << b.xmax() << "," << b.ymax() << " fillstyle transparent solid 0.5 fillcolor \"" << color << "\" behind # " << l.first << '\n';
        }
      }
    }
    int dx{std::max(2, _bbox.width()/100)};
    int dy{std::max(2, _bbox.height()/100)};
    if (_sol) {
      const Node* n = _sol;
      const Node* prev = _sol->parent();
      while (prev) {
        if (prev->z() != n->z()) {
          Geom::Rect b(n->x() - dx, n->y() - dy, n->x() + dx, n->y() + dy);
          const auto& color = LAYER_COLORS[n->z() % LAYER_COLORS.size()];
          ofs << "set object " << cnt++ << " circle at ";
          ofs << n->x() << "," << n->y() << " size " << dx << " fillstyle transparent solid 0.5 fillcolor \"" << color << "\" behind\n";
        }
        n = prev;
        prev = prev->parent();
      }
    }
    ofs << "plot[:][:] '-' using 1:2 w filledcurves lt -1 lw 2 lc 'red', '-' using 1:2 w filledcurves lt -1 lw 2 lc 'blue', '-' using 1:2 w l lt -1 lw 3 lc 6\n";
    for (auto& s : _sources) {
      Geom::Rect b(s->x() - dx, s->y() - dy, s->x() + dx, s->y() + dy);
      ofs << b.xmin() << " " << b.ymin() << "\n";
      ofs << b.xmax() << " " << b.ymin() << "\n";
      ofs << b.xmax() << " " << b.ymax() << "\n";
      ofs << b.xmin() << " " << b.ymax() << "\n";
      ofs << b.xmin() << " " << b.ymin() << "\n\n";
    }
    ofs << "EOF\n";
    for (auto& t : _targets) {
      Geom::Rect b(t->x() - dx, t->y() - dy, t->x() + dx, t->y() + dy);
      ofs << b.xmin() << " " << b.ymin() << "\n";
      ofs << b.xmax() << " " << b.ymin() << "\n";
      ofs << b.xmax() << " " << b.ymax() << "\n";
      ofs << b.xmin() << " " << b.ymax() << "\n";
      ofs << b.xmin() << " " << b.ymin() << "\n\n";
    }
    ofs << "EOF\n\n";
    if (_sol) {
      const Node* n = _sol;
      const Node* prev = _sol->parent();
      while (prev) {
        ofs << n->x() << ' ' << n->y() << ' ' << n->z() << '\n';
        n = prev;
        prev = prev->parent();
        if (!prev && n) {
          ofs << n->x() << ' ' << n->y() << ' ' << n->z() << '\n';
        }
      }
    }
    ofs << "EOF\n\n";
    ofs << "set size ratio GPVAL_DATA_Y_MAX/GPVAL_DATA_X_MAX\nrepl\npause -1";

  }
}


/*void Router::writeSTO() const
{
  std::ofstream ofs(_name + "_route.sto");
  COUT << "writing sto to " << _name << "_route.sto\n";
  if (ofs.is_open()) {
    for (auto& s : _sources) {
      ofs << "Source " << s->x() << ' ' << s->y() << ' ' << s->z() << '\n';
    }
    for (auto& t : _targets) {
      ofs << "Target " << t->x() << ' ' << t->y() << ' ' << t->z() << '\n';
    }
    for (auto& l : _tobstacles) {
      for (auto& o : l.second) {
        ofs << "Obstacle " << o.xmin() << ' ' << o.ymin() << ' ' << o.width() << ' ' << o.height() << ' ' << l.first << '\n';
      }
    }
  }
}*/

void Router::addObstacles(const Geom::LayerRects& lr, const bool temp, const bool noCoverHoles)
{
  for (auto& l : lr) {
    const auto& layer = l.first;
    for (const auto& r : l.second) {
      /*bool olsrcortgt{false};
      for (auto src : {true, false}) {
        const auto& shapes = src ? _sourceshapes : _targetshapes;
        const auto it = shapes.find(layer);
        if (it != shapes.end()) {
          for (auto& sr : it->second) {
            if (sr.overlaps(r, true)) {
              olsrcortgt = true;
              break;
            }
          }
        }
        if (olsrcortgt) break;
      }*/
      //if (!olsrcortgt) {
        if (temp && noCoverHoles) {
          _ptobstaclesNoHole[layer] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        } else if (temp) {
          _ptobstacles[layer] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        } else {
          _pobstacles[layer] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        }
      //}
    }
  }
}

void Router::updatendr(const bool usendr, const std::map<int, int>& ndrwidths,
    const std::map<int, int>& ndrspaces, const std::map<int, DRC::Direction>& ndrdirs,
    const std::set<int>& preflayers, const std::map<int, DRC::ViaArray>& ndrvias)
{
  _ndrwidthx.clear(); _ndrwidthy.clear();
  _ndrspacex.clear(); _ndrspacey.clear();
  _ndrwidthx.resize(_widthx.size(), INT_MAX);
  _ndrwidthy.resize(_widthy.size(), INT_MAX);
  _ndrspacex.resize(_spacex.size(), INT_MAX);
  _ndrspacey.resize(_spacey.size(), INT_MAX);
  _preflayers = preflayers;
  if (usendr) {
    if (!ndrdirs.empty() || !preflayers.empty()) _cf.updatendr(ndrdirs, preflayers);
    else _cf.resetdirs();
    if (!ndrspaces.empty()) {
      _ndrspacex = _spacex;
      _ndrspacey = _spacey;
      for (auto& it : ndrspaces) {
        _ndrspacex[it.first] = it.second;
        _ndrspacey[it.first] = it.second;
      }
    }
    if (!ndrwidths.empty()) {
      _ndrwidthx = _widthx;
      _ndrwidthy = _widthy;
      for (auto& it : ndrwidths) {
        _ndrwidthx[it.first] = it.second;
        _ndrwidthy[it.first] = it.second;
      }
    } else if (preflayers.empty() && _usepinwidth) {
      if (_sourceshapes.size() == 1) {
        auto itsrc = _sourceshapes.begin();
        auto ittgt = _targetshapes.find(itsrc->first);

        if (ittgt != _targetshapes.end() 
            && ittgt->second.size() == 1
            && itsrc->second.size() == 1) {
          auto z = itsrc->first;
          if ((itsrc->second.begin()->width() < 10 * itsrc->second.begin()->height()) 
              && (itsrc->second.begin()->height() < 10 * itsrc->second.begin()->width())
              && (ittgt->second.begin()->width() < 10 * ittgt->second.begin()->height())
              && (ittgt->second.begin()->height() < 10 * ittgt->second.begin()->width())) {
            if (_cf.isVert(z)) {
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->width());
            }
            if (_cf.isHor(z)) {
              _ndrwidthx[z] = std::min(_ndrwidthx[z], itsrc->second.begin()->height());
              _ndrwidthx[z] = std::min(_ndrwidthx[z], ittgt->second.begin()->height());
            }
          } else {
            if (_cf.isVert(z) && _cf.isHor(z)) {
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->height());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->height());
              _ndrwidthx[z] = _ndrwidthy[z];
            }
          }
        }
      }
      if (_targetshapes.size() == 1) {
        auto ittgt = _targetshapes.begin();
        auto itsrc = _sourceshapes.find(ittgt->first);
        if (itsrc != _sourceshapes.end() 
            && ittgt->second.size() == 1
            && itsrc->second.size() == 1) {
          auto z = ittgt->first;
          if ((itsrc->second.begin()->width() < 10 * itsrc->second.begin()->height()) 
              && (itsrc->second.begin()->height() < 10 * itsrc->second.begin()->width())
              && (ittgt->second.begin()->width() < 10 * ittgt->second.begin()->height())
              && (ittgt->second.begin()->height() < 10 * ittgt->second.begin()->width())) {
            if (_cf.isVert(z)) {
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->width());
            }
            if (_cf.isHor(z)) {
              _ndrwidthx[z] = std::min(_ndrwidthx[z], itsrc->second.begin()->height());
              _ndrwidthx[z] = std::min(_ndrwidthx[z], ittgt->second.begin()->height());
            }
          } else {
            if (_cf.isVert(z) && _cf.isHor(z)) {
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->width());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], itsrc->second.begin()->height());
              _ndrwidthy[z] = std::min(_ndrwidthy[z], ittgt->second.begin()->height());
              _ndrwidthx[z] = _ndrwidthy[z];
            }
          }
        }
      }
    }
    for (unsigned i = 0; verboseAt(LogLevel::ELEMENT) && i < _ndrwidthx.size(); ++i) {
      COUT << "after updatendr layer : " << i << " width : " << _widthx[i] << ' ' << _widthy[i];
      if (_ndrwidthx[i] != INT_MAX) {
        COUT << " ndr widthx : " << _ndrwidthx[i] ;
      }
      if (_ndrwidthy[i] != INT_MAX) {
        COUT << " ndr widthy : " << _ndrwidthy[i];
      }
      if (_ndrspacex[i] != INT_MAX) {
        COUT << " ndr spacex : " << _ndrspacex[i] ;
      }
      if (_ndrspacey[i] != INT_MAX) {
        COUT << " ndr spacey : " << _ndrspacey[i];
      }
      COUT << '\n';
    }
  }
//#if DEBUG
  for (unsigned i = 0; verboseAt(LogLevel::ELEMENT) && i < _ndrwidthx.size(); ++i) {
    COUT << "layer : " << i << " width : " << _widthx[i] << ' ' << _widthy[i];
    if (_ndrwidthx[i] != INT_MAX) {
      COUT << " ndr widthx : " << _ndrwidthx[i] ;
    }
    if (_ndrwidthy[i] != INT_MAX) {
      COUT << " ndr widthy : " << _ndrwidthy[i];
    }
    COUT << '\n';
  }
//#endif
  /*if (_targetshapes.size() == 1) {
    auto it = _targetshapes.begin();
    if (it->second.size() == 1) {
      auto z = it->first;
      if (_cf.isVert(z)) {
        _ndrwidthy[z] = std::min(_ndrwidthy[z], it->second.begin()->width());
      }
      if (_cf.isHor(z)) {
        _ndrwidthx[z] = std::min(_ndrwidthx[z], it->second.begin()->height());
      }
    }
  }*/
  constructVias(&ndrvias);
  createSourceTargetNodes();
}

// The Hanan grid already has every obstacle cut out of it, so "the point lies in
// a free interval" is the same predicate snap() and expandNode move by: an escape
// point that fails it cannot be left, and as a target cannot be entered. A pure
// via escape needs no in-plane room, only a legal via, so it is asked separately.
bool Router::escapeUsable(const Node* n) const
{
  const int z = n->z();
  if (z < 0) return true;
  for (const bool vert : {true, false}) {
    const auto& grids = vert ? _hanangridv : _hanangridh;
    if (z >= static_cast<int>(grids.size())) continue;
    const auto& grid = grids[z];
    const int pos = vert ? n->x() : n->y();
    const int lkp = vert ? n->y() : n->x();
    auto itp = grid.find(pos);
    if (itp == grid.end()) continue;
    for (const auto& r : itp->second) {
      if (lkp >= r.first && lkp <= r.second) return true;
    }
  }
  for (const bool up : {true, false}) {
    if (!(up ? n->viaup() : n->viadown())) continue;
    const Via* v = isViaValid(n, up);
    const bool ok = (v != nullptr);
    delete v;
    if (ok) return true;
  }
  return false;
}

// FNV-1a over everything findSol's search loop depends on. _tobstacles is the
// fully resolved, bbox-clipped, bloated obstacle set that both the Hanan grid and
// _ltree are built from, so hashing it covers obstacles, bbox and spacing at once.
unsigned long long Router::searchKey(const int pass) const
{
  unsigned long long h = 1469598103934665603ULL;
  auto mix = [&h](const long long v) {
    unsigned long long x = static_cast<unsigned long long>(v);
    for (int i = 0; i < 8; ++i) { h ^= (x & 0xff); h *= 1099511628211ULL; x >>= 8; }
  };
  for (const char c : _name) mix(c);
  mix(pass);
  // deliberately NOT the attempt number: everything it changes -- same-net
  // obstacle tracing, boundary escapes, seed-all-polys -- already shows up in
  // _tobstacles or in the entry-point set below. Keying on it would make every
  // attempt look like a fresh problem and the memo would never hit.
  mix(static_cast<long long>(_maxExpansions));
  if (_gridprune > 0) mix(_gridprune);
  mix((_usepinwidth ? 1 : 0) | (_cornerEscape ? 2 : 0) | (_relaxViaEscape ? 4 : 0)
      | (_relaxSrcViaEscape ? 8 : 0) | (_relaxTgtViaEscape ? 16 : 0)
      | (_rsmtcorridor ? 32 : 0)
      // the via-pad halo lines are grid lines only: the obstacles and the entry
      // points are the same with and without them, the problem is not. Without
      // this the halo fallback pass inherits every failure of the passes before
      // it and never searches its denser grid for exactly the wires it is for.
      | (_padHaloLines ? 64 : 0));
  for (const auto& v : {_ndrwidthx, _ndrwidthy, _ndrspacex, _ndrspacey}) {
    for (const int n : v) mix(n);
  }
  // grid lines given from outside (a coupling zone's edges, the tracks handed to a net routed again): as with the
  // halo lines, the obstacles are the same with and without them and the problem is not
  for (const auto* c : {&_zoneXCoords, &_zoneYCoords}) {
    mix(static_cast<long long>(c->size()));
    for (const int n : *c) mix(n);
  }
  for (const auto& l : _tobstacles) {
    mix(l.first);
    mix(static_cast<long long>(l.second.size()));
    for (const auto& r : l.second) {
      mix(r.xmin()); mix(r.ymin()); mix(r.xmax()); mix(r.ymax());
    }
  }
  for (const bool src : {true, false}) {
    const auto& set = src ? _sources : _targets;
    mix(static_cast<long long>(set.size()));
    for (const auto* n : set) {
      mix(n->x()); mix(n->y()); mix(n->z()); mix(n->hwx()); mix(n->hwy());
      mix((n->viaup() ? 1 : 0) | (n->viadown() ? 2 : 0) | (n->expandeast() ? 4 : 0)
          | (n->expandwest() ? 8 : 0) | (n->expandnorth() ? 16 : 0)
          | (n->expandsouth() ? 32 : 0) | (n->noVia() ? 64 : 0));
    }
  }
  return h;
}

// Segments of free space on one grid line: a vertical line at x carries free y
// intervals, a horizontal line at y carries free x intervals. A route is a walk
// over such segments, crossing from one to a perpendicular one where they meet
// and stepping between layers where two segments share a point. Walking that
// graph from the sources answers "can any target be reached" without a priority
// queue, a cost model, or via legality -- and because every A* move is also a
// move here, a "no" is conclusive.
bool Router::escapesConnected() const
{
  struct Seg { int line, lo, hi, z; bool vert; };
  std::vector<Seg> segs;
  // (z, vert, line) -> indices of that line's segments, in interval order
  std::map<std::tuple<int, int, int>, std::pair<int, int>> byLine;
  for (const bool vert : {true, false}) {
    const auto& grids = vert ? _hanangridv : _hanangridh;
    for (int z = 0; z < static_cast<int>(grids.size()); ++z) {
      for (const auto& line : grids[z]) {
        const int first = static_cast<int>(segs.size());
        for (const auto& r : line.second) {
          segs.push_back(Seg{line.first, r.first, r.second, z, vert});
        }
        if (static_cast<int>(segs.size()) > first) {
          byLine.emplace(std::make_tuple(z, vert ? 1 : 0, line.first),
                         std::make_pair(first, static_cast<int>(segs.size())));
        }
      }
    }
  }
  if (segs.empty()) return true;

  auto segAt = [&](const int z, const bool vert, const int line, const int pos) -> int {
    auto it = byLine.find(std::make_tuple(z, vert ? 1 : 0, line));
    if (it == byLine.end()) return -1;
    for (int i = it->second.first; i < it->second.second; ++i) {
      if (pos >= segs[i].lo && pos <= segs[i].hi) return i;
    }
    return -1;
  };
  // every segment through (x,y) on layer z, whichever orientation
  auto segsThrough = [&](const int z, const int x, const int y, std::vector<int>& out) {
    const int a = segAt(z, true, x, y);
    if (a >= 0) out.push_back(a);
    const int b = segAt(z, false, y, x);
    if (b >= 0) out.push_back(b);
  };

  // HANAN_DEBUG_ESCAPE=1 traces this reachability walk to stderr
  const bool debugEscape = getenv("HANAN_DEBUG_ESCAPE") != nullptr;

  std::vector<char> seen(segs.size(), 0);
  std::vector<int> stack;
  if (debugEscape) {
    CERR << "DEBUGESCAPE for " << _name << '\n';
    for (const auto* t : _targets) CERR << "DEBUGESCAPE target " << t->x() << ' ' << t->y() << ' ' << t->z() << '\n';
    for (const auto* s : _sources) CERR << "DEBUGESCAPE source " << s->x() << ' ' << s->y() << ' ' << s->z() << '\n';
    for (auto& l : _tobstacles) {
      CERR << "DEBUGESCAPE _tobstacles layer " << l.first << " (" << l.second.size() << "):";
      for (auto& r : l.second) CERR << " [" << r.xmin() << ',' << r.ymin() << "-" << r.xmax() << ',' << r.ymax() << ']';
      CERR << '\n';
    }
  }
  for (const auto* t : _targets) {
    std::vector<int> hit;
    segsThrough(t->z(), t->x(), t->y(), hit);
    if (debugEscape) CERR << "DEBUGESCAPE target hits " << hit.size() << '\n';
    for (const int i : hit) seen[i] = 2;          // 2 marks a target segment
  }
  for (const auto* s : _sources) {
    std::vector<int> hit;
    segsThrough(s->z(), s->x(), s->y(), hit);
    if (debugEscape) CERR << "DEBUGESCAPE source hits " << hit.size() << '\n';
    for (const int i : hit) {
      if (seen[i] == 2) return true;
      if (!seen[i]) { seen[i] = 1; stack.push_back(i); }
    }
  }
  if (stack.empty()) {
    if (debugEscape) CERR << "DEBUGESCAPE stack empty, returning true\n";
    return true;   // no source sits on the grid; not our call
  }

  int visits = 0;
  auto reach = [&](const int i) {
    if (i < 0) return false;
    if (seen[i] == 2) return true;
    if (!seen[i]) { seen[i] = 1; stack.push_back(i); }
    return false;
  };
  while (!stack.empty()) {
    if (++visits > REACH_VISIT_LIMIT) return true;   // inconclusive, let A* decide
    const Seg s = segs[stack.back()];
    stack.pop_back();
    if (debugEscape) CERR << "DEBUGESCAPE pop line=" << s.line << " lo=" << s.lo << " hi=" << s.hi << " z=" << s.z << " vert=" << s.vert << '\n';
    // perpendicular lines crossing this segment, on this layer and its neighbours
    for (int dz = -1; dz <= 1; ++dz) {
      const int z = s.z + dz;
      if (z < _minLayer || z > _maxLayer) continue;
      const auto& cross = s.vert ? _hanangridh[z] : _hanangridv[z];
      int ccount = 0;
      for (auto it = cross.lower_bound(s.lo); it != cross.end() && it->first <= s.hi; ++it) {
        ++ccount;
        const int segidx = segAt(z, !s.vert, it->first, s.line);
        if (debugEscape) {
          CERR << "DEBUGESCAPE  dz=" << dz << " z=" << z << " cross_line=" << it->first << " segidx=" << segidx;
          if (segidx < 0) {
            // log the candidate line free intervals
            auto bl = byLine.find(std::make_tuple(z, !s.vert ? 1 : 0, it->first));
            if (bl == byLine.end()) {
              CERR << " (no line at " << it->first << " on layer " << z << ")";
            } else {
              CERR << " (line " << it->first << " free intervals:";
              for (int i = bl->second.first; i < bl->second.second; ++i) {
                CERR << " [" << segs[i].lo << ',' << segs[i].hi << ']';
              }
              CERR << ", looking for " << s.line << ")";
            }
          }
          CERR << '\n';
        }
        if (reach(segidx)) return true;
      }
      if (debugEscape) CERR << "DEBUGESCAPE  dz=" << dz << " z=" << z << " cross candidates=" << ccount << '\n';
      if (dz == 0) continue;
      // and the same-orientation line directly above or below
      auto it = byLine.find(std::make_tuple(z, s.vert ? 1 : 0, s.line));
      if (it == byLine.end()) continue;
      for (int i = it->second.first; i < it->second.second; ++i) {
        if (segs[i].lo <= s.hi && segs[i].hi >= s.lo && reach(i)) return true;
      }
    }
  }
  if (debugEscape) CERR << "DEBUGESCAPE exhausted stack, visits=" << visits << ", returning false\n";
  return false;
}

bool Router::targetsBoxedIn() const
{
  // a segment by its place in the grid: layer and direction, line, range
  typedef std::tuple<int, int, int> SegId;
  std::set<SegId> seen;
  std::vector<SegId> stack;
  std::map<std::tuple<int, int, int>, bool> via;    // (x, y, lower layer) -> legal from either side
  int checks{0};
  auto lines = [&](const int z, const bool vert) -> const HananLines& { return vert ? _hanangridv[z] : _hanangridh[z]; };
  auto onGrid = [&](const int z) {
    return z >= _minLayer && z <= _maxLayer && z < static_cast<int>(_hanangridv.size()) && z < static_cast<int>(_hanangridh.size());
  };
  auto push = [&](const int z, const bool vert, const HananLines::const_iterator& it, const int pos) {
    for (size_t i = 0; i < it->second.size(); ++i) {
      if (pos < it->second[i].first || pos > it->second[i].second) continue;
      const SegId id(z * 2 + (vert ? 1 : 0), static_cast<int>(it - lines(z, vert).begin()), static_cast<int>(i));
      if (seen.insert(id).second) stack.push_back(id);
    }
  };
  auto legal = [&](const int x, const int y, const int lower) {
    const auto key = std::make_tuple(x, y, lower);
    auto it = via.find(key);
    if (it != via.end()) return it->second;
    ++checks;
    bool ok{false};
    for (const bool up : {true, false}) {
      const Node probe(x, y, up ? lower : lower + 1);
      const Via* v = isViaValid(&probe, up);
      ok = (v != nullptr);
      delete v;
      if (ok) break;
    }
    return via.emplace(key, ok).first->second;
  };
  // every node of the other side is a way in: the sources' own segments, one layer around them included
  std::set<SegId> goal;
  auto touch = [&](const Node* n, const int z) {
    if (!onGrid(z)) return;
    for (const bool vert : {true, false}) {
      auto it = lines(z, vert).find(vert ? n->x() : n->y());
      if (it != lines(z, vert).end()) push(z, vert, it, vert ? n->y() : n->x());
    }
  };
  for (const auto* s : _sources)
    for (int dz = -1; dz <= 1; ++dz) touch(s, s->z() + dz);
  goal.swap(seen);
  stack.clear();
  for (const auto* t : _targets)
    for (int dz = -1; dz <= 1; ++dz) touch(t, t->z() + dz);
  if (goal.empty() || seen.empty()) return false;      // a side off the grid: not for this walk to say
  for (const auto& id : seen) if (goal.count(id)) return false;
  while (!stack.empty()) {
    const SegId id = stack.back();
    stack.pop_back();
    if (goal.count(id)) return false;
    const int z = std::get<0>(id) / 2;
    const bool vert = std::get<0>(id) % 2;
    const auto& line = *(lines(z, vert).begin() + std::get<1>(id));
    const IntPair r = line.second[std::get<2>(id)];
    for (int dz = -1; dz <= 1; ++dz) {
      if (!onGrid(z + dz)) continue;
      const auto& cross = lines(z + dz, !vert);
      for (auto it = cross.lower_bound(r.first); it != cross.end() && it->first <= r.second; ++it) {
        const int x = vert ? line.first : it->first, y = vert ? it->first : line.first;
        if (dz && !legal(x, y, std::min(z, z + dz))) continue;
        push(z + dz, !vert, it, line.first);
        if (checks > PROBE_VIAS) return false;
      }
      if (dz == 0) continue;
      // the same line one layer away: a via anywhere along the overlap, taken as legal
      const auto& same = lines(z + dz, vert);
      auto it = same.find(line.first);
      if (it == same.end()) continue;
      for (size_t i = 0; i < it->second.size(); ++i) {
        if (it->second[i].first > r.second || it->second[i].second < r.first) continue;
        const SegId o((z + dz) * 2 + (vert ? 1 : 0), static_cast<int>(it - same.begin()), static_cast<int>(i));
        if (seen.insert(o).second) stack.push_back(o);
      }
    }
  }
  return true;
}

// Where a failed search stopped, for deciding what could fix it. Distances are Manhattan, in database units:
//   D            the closest source to the closest target
//   astar_reach  how far the nodes the search expanded got from the nearest source (-1 when it did not search)
//   astar_near   how close they came to the nearest target
// and the same on the grid alone, ignoring cost, budget and via checks: walking the free grid segments from the
// sources (s_*) and, separately, from the targets (t_*): how many segments each side reaches, how far it gets from
// its own pins, how close it comes to the other side's, and whether the two walks meet.
void Router::failWhere(const char* why, const int attempt) const
{
  static const bool on = std::getenv("HANAN_FAILWHERE") != nullptr;
  if (!on) return;
  auto distTo = [](const NodeSet& set, const long long x, const long long y) {
    long long d = LLONG_MAX;
    for (const auto* m : set) d = std::min(d, std::llabs(m->x() - x) + std::llabs(m->y() - y));
    return d;
  };
  long long D = LLONG_MAX;
  for (const auto* a : _sources) D = std::min(D, distTo(_targets, a->x(), a->y()));
  long long areach = -1, anear = -1;
  _nodes.forEach([&](Node* n) {
    if (!n->closed() || n->parent() == nullptr) return;   // expanded nodes only, starts aside
    areach = std::max(areach, distTo(_sources, n->x(), n->y()));
    const long long t = distTo(_targets, n->x(), n->y());
    anear = (anear < 0) ? t : std::min(anear, t);
  });
  struct Seg { int line, lo, hi, z; bool vert; };
  std::vector<Seg> segs;
  std::map<std::tuple<int, int, int>, std::pair<int, int>> byLine;
  for (const bool vert : {true, false}) {
    const auto& grids = vert ? _hanangridv : _hanangridh;
    for (int z = 0; z < static_cast<int>(grids.size()); ++z)
      for (const auto& line : grids[z]) {
        const int first = static_cast<int>(segs.size());
        for (const auto& r : line.second) segs.push_back(Seg{line.first, r.first, r.second, z, vert});
        if (static_cast<int>(segs.size()) > first)
          byLine.emplace(std::make_tuple(z, vert ? 1 : 0, line.first), std::make_pair(first, static_cast<int>(segs.size())));
      }
  }
  auto segAt = [&](const int z, const bool vert, const int line, const int pos) -> int {
    auto it = byLine.find(std::make_tuple(z, vert ? 1 : 0, line));
    if (it == byLine.end()) return -1;
    for (int i = it->second.first; i < it->second.second; ++i)
      if (pos >= segs[i].lo && pos <= segs[i].hi) return i;
    return -1;
  };
  // nearest and farthest points of a segment from a set of pins
  auto segNear = [&](const Seg& g, const NodeSet& set) {
    long long d = LLONG_MAX;
    for (const auto* m : set) {
      const long long a = g.vert ? m->x() : m->y(), b = g.vert ? m->y() : m->x();
      const long long off = (b < g.lo) ? g.lo - b : (b > g.hi ? b - g.hi : 0);
      d = std::min(d, std::llabs(a - g.line) + off);
    }
    return d;
  };
  auto segFar = [&](const Seg& g, const NodeSet& set) {
    long long d = LLONG_MAX;   // the farther end, measured to the pin nearest it
    for (const int e : {g.lo, g.hi}) {
      long long de = LLONG_MAX;
      for (const auto* m : set) {
        const long long a = g.vert ? m->x() : m->y(), b = g.vert ? m->y() : m->x();
        de = std::min(de, std::llabs(a - g.line) + std::llabs(b - e));
      }
      d = (d == LLONG_MAX) ? de : std::max(d, de);
    }
    return d;
  };
  // walk from one side's pins; returns segments reached, farthest reach from own pins, nearest to the other side
  std::vector<char> mark[2];
  auto walk = [&](const NodeSet& from, const NodeSet& to, std::vector<char>& seen,
                  long long& nseg, long long& reach, long long& near) {
    seen.assign(segs.size(), 0);
    std::vector<int> stack;
    for (const auto* p : from) {
      for (const int i : {segAt(p->z(), true, p->x(), p->y()), segAt(p->z(), false, p->y(), p->x())})
        if (i >= 0 && !seen[i]) { seen[i] = 1; stack.push_back(i); }
    }
    nseg = 0; reach = 0; near = LLONG_MAX;
    long long visits = 0;
    while (!stack.empty() && ++visits < 2000000) {
      const Seg g = segs[stack.back()];
      stack.pop_back();
      ++nseg;
      reach = std::max(reach, segFar(g, from));
      near = std::min(near, segNear(g, to));
      for (int dz = -1; dz <= 1; ++dz) {
        const int z = g.z + dz;
        if (z < _minLayer || z > _maxLayer) continue;
        const auto& cross = g.vert ? _hanangridh[z] : _hanangridv[z];
        for (auto it = cross.lower_bound(g.lo); it != cross.end() && it->first <= g.hi; ++it) {
          const int i = segAt(z, !g.vert, it->first, g.line);
          if (i >= 0 && !seen[i]) { seen[i] = 1; stack.push_back(i); }
        }
        if (dz == 0) continue;
        auto it = byLine.find(std::make_tuple(z, g.vert ? 1 : 0, g.line));
        if (it == byLine.end()) continue;
        for (int i = it->second.first; i < it->second.second; ++i)
          if (segs[i].lo <= g.hi && segs[i].hi >= g.lo && !seen[i]) { seen[i] = 1; stack.push_back(i); }
      }
    }
    if (near == LLONG_MAX) near = -1;
  };
  long long sn, sr, snear, tn, tr, tnear;
  walk(_sources, _targets, mark[0], sn, sr, snear);
  walk(_targets, _sources, mark[1], tn, tr, tnear);
  bool meet = false;
  for (size_t i = 0; i < segs.size() && !meet; ++i) meet = mark[0][i] && mark[1][i];
  COUT << "FAILWHERE net=" << _name << " pass=" << attempt << " why=" << why << " D=" << D
       << " astar_reach=" << areach << " astar_near=" << anear << " expansions=" << _expansions
       << " s_segs=" << sn << " s_reach=" << sr << " s_near=" << snear
       << " t_segs=" << tn << " t_reach=" << tr << " t_near=" << tnear
       << " segs=" << segs.size() << " meet=" << (meet ? 1 : 0) << '\n';
}

bool Router::pruneDeadEscapes()
{
  if (!_pruneEscapes) return false;
  size_t removed = 0;
  for (auto* set : {&_sources, &_targets}) {
    NodeSet keep;
    for (auto* n : *set) {
      if (escapeUsable(n)) keep.insert(n);
    }
    // If every entry point is unusable the net has no escape at all; leave the
    // set alone so the failure is reported exactly as it was before.
    if (keep.empty() || keep.size() == set->size()) continue;
    removed += set->size() - keep.size();
    *set = std::move(keep);
  }
  if (removed) {
    COUT_AT(LogLevel::NET) << "pruned " << removed << " blocked escape point(s) for " << _name << '\n';
  }
  return removed > 0;
}

// Manhattan gap between a candidate pin polygon and the far terminal's extent.
static long long rectGap(const Geom::Rect& r, const Geom::Rect& b)
{
  const long long dx = std::max(0, std::max(b.xmin() - r.xmax(), r.xmin() - b.xmax()));
  const long long dy = std::max(0, std::max(b.ymin() - r.ymax(), r.ymin() - b.ymax()));
  return dx + dy;
}

void Router::createSourceTargetNodes()
{
  _escapecells.clear();   // a rebuild thins afresh, or only each rectangle's nearest point survives
  for (const bool src : {true, false}) {
    bool prefLayerShape{false};
    if (!_preflayers.empty()) {
      for (const auto& l : (src ? _sourceshapes : _targetshapes)) {
        if (_preflayers.find(l.first) != _preflayers.end()) {
          prefLayerShape = true;
          break;
        }
      }
    }
    std::vector<std::pair<int, Geom::Rect>> cands;
    for (const auto& l : (src ? _psources : _ptargets)) {
      if (prefLayerShape && _preflayers.find(l.first) == _preflayers.end()) continue;
      PRects prects;
      get_rectangles(prects, l.second);
      for (auto& pr : prects) {
        cands.emplace_back(l.first, Geom::Rect(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr)));
      }
    }
    if (limitSeedPolys() && static_cast<int>(cands.size()) > _maxSeedPolys) {
      Geom::Rect far;
      for (const auto& l : (src ? _targetshapes : _sourceshapes)) {
        for (const auto& r : l.second) far.merge(r);
      }
      if (far.valid()) {
        // nearest first, then a coordinate tie-break so the kept set does not
        // depend on polygon iteration order
        std::sort(cands.begin(), cands.end(),
          [&far](const std::pair<int, Geom::Rect>& a, const std::pair<int, Geom::Rect>& b) {
            const long long da = rectGap(a.second, far), db = rectGap(b.second, far);
            if (da != db) return da < db;
            if (a.first != b.first) return a.first < b.first;
            if (a.second.xmin() != b.second.xmin()) return a.second.xmin() < b.second.xmin();
            if (a.second.ymin() != b.second.ymin()) return a.second.ymin() < b.second.ymin();
            if (a.second.xmax() != b.second.xmax()) return a.second.xmax() < b.second.xmax();
            return a.second.ymax() < b.second.ymax();
          });
        COUT_AT(LogLevel::NET) << "seeding " << _maxSeedPolys << " of " << cands.size() << ' '
             << (src ? "source" : "target") << " pin polygon(s) nearest the other end for "
             << _name << '\n';
        cands.resize(_maxSeedPolys);
      }
    }
    for (auto& c : cands) addSourceTarget(c.second, c.first, src);
  }
}

// +2 when the pad on the node's own layer runs along the wire arriving there
// (falling back to that layer's preferred direction when the arrival is not a
// same-layer run), +1 when the pad on the far layer runs along that layer's
// preferred direction. Square pads score nothing either way.
int Router::viaPadAlign(const Node* n, const bool up, const Via& v) const
{
  const Geom::Rect& nearpad = up ? v.lpad() : v.upad();
  const Geom::Rect& farpad  = up ? v.upad() : v.lpad();
  const int fz = up ? v.u() : v.l();
  auto longAxisVert = [](const Geom::Rect& r, bool& vert) {
    if (r.height() == r.width()) return false;
    vert = r.height() > r.width();
    return true;
  };
  int score = 0;
  bool padvert = false;
  if (longAxisVert(nearpad, padvert)) {
    const Node* p = n->parent();
    bool want;
    if (p && p->z() == n->z() && (p->x() == n->x()) != (p->y() == n->y())) {
      want = (p->x() == n->x());            // arrived along a vertical run
    } else {
      want = _cf.isVert(n->z());            // no run to go on: the layer's own direction
    }
    if (padvert == want) score += 2;
  }
  if (fz >= _minLayer && fz <= _maxLayer && longAxisVert(farpad, padvert)) {
    if (padvert == _cf.isVert(fz)) score += 1;
  }
  return score;
}

bool Router::cutClearOfSameNet(const int layer, const Geom::Rect& c) const
{
  const auto it = _sameNetCuts.find(layer);
  if (it == _sameNetCuts.end()) return true;
  const int sx = _lf.spacex(layer), sy = _lf.spacey(layer);
  for (const auto& o : it->second) {
    if (o.xmin() == c.xmin() && o.ymin() == c.ymin() && o.xmax() == c.xmax() && o.ymax() == c.ymax())
      continue;                                         // stacked on our own via
    if (o.bloatby(sx, sy).overlaps(c, false)) return false;
  }
  return true;
}

// Cut spacing is checked against cutRects(), not cuts(): cuts() is only
// filled for via ARRAYS, so a single-cut via -- every via here in practice --
// skipped the check entirely and could land 50 nm from an existing via1
// (via.2, 0.17 um); cutRects() falls back to the single cut.
// Via-layer obstacles in _ltree are already grown by the cut spacing
// (generateHananGrid), so a cut is blocked exactly when it overlaps one;
// growing them again here demanded twice the rule.
const Via* Router::isViaValid(const Node* n, const bool up) const
{
  Via* via{nullptr};
  const Geom::Rect* pin = pinShapeAt(n->x(), n->y(), n->z());
  Via* best{nullptr};
  long long bestOverlap{-1};
  int legal{0}, chosen{0};
  auto consider = [&](Via*& cand) {
    // Without -viaalign a mid-path via takes the first candidate that is legal,
    // which is how every via away from a pin used to be chosen.
    if (!pin && !_viaAlign) { best = cand; cand = nullptr; return true; }
    ++legal;
    // Pin overlap still decides wherever there is a pin to overlap; alignment
    // only breaks its ties, and stands alone mid-path.
    const long long ov = pin ? padPinOverlap(up ? cand->lpad() : cand->upad(), *pin) : 0;
    const long long sc = ov * 8 + (_viaAlign ? viaPadAlign(n, up, *cand) : 0);
    if (sc > bestOverlap) { delete best; bestOverlap = sc; best = cand; chosen = legal; }
    else delete cand;
    cand = nullptr;
    return false;
  };
  auto report = [&]() {
    if (legal > 1 && verboseAt(LogLevel::ELEMENT)) {
      COUT << "VIAPAD " << (chosen == 1 ? "kept" : "switched") << " : " << legal
           << " legal vias at (" << n->x() << ',' << n->y() << ") z=" << n->z()
           << (up ? " up" : " down") << " -> #" << chosen
           << " overlap=" << bestOverlap << '\n';
    }
  };
  if (up) {
    if (n->z() < _maxLayer && !_upVias[n->z()].empty()) {
      auto aboveLayer = _aboveViaLayer[n->z()];
      if (aboveLayer >= 0) {
        for (auto& v : _upVias[n->z()]) {
          delete via;
          via = new Via(*v, Geom::Point(n->x(), n->y()));
          auto it = _ltree.find(aboveLayer);
          if (it != _ltree.end()) {
            Geom::Rects& nbrs = _viaNbrs; nbrs.clear();
            it->second.search(nbrs, via->bbox().bloatby(_lf.spacex(aboveLayer), _lf.spacey(aboveLayer)));
            for (auto& o : nbrs) {
              for (auto& c : via->cutRects()) {
                if (o.overlaps(c, false)) {
                  delete via;
                  via = nullptr;
                  break;
                }
              }
              if (via == nullptr) break;
            }
          }
          if (via) {
            for (auto& c : via->cutRects()) {
              if (!cutClearOfSameNet(aboveLayer, c)) { delete via; via = nullptr; break; }
            }
          }
          if (via) {
            //COUT << "verifying via : " << via->l() << ',' << via->u() << " lpad : " << via->lpad().str() << " upad : " << via->upad().str() << " cuts : ";
            //for (auto& c : via->cuts()) {
            //    COUT << c.str() << ' ';
            //}
            //COUT << '\n';
            //n->print("verifying : ");
            // last-resort escape: relax spacing to MIN_ESCAPE_SPACE for BOTH pads of
            // this one via candidate -- not just the pad on the layer the check
            // happens to be looking at -- whenever the via connects to a registered
            // source/target pin on either of its two layers (covers escaping FROM
            // that pin as well as landing ON it from the adjacent layer). Never
            // applies to a mid-path via.
            const bool relaxThisVia =
                (_relaxSrcViaEscape && (isSourceAt(n->x(), n->y(), via->l()) || isSourceAt(n->x(), n->y(), via->u()))) ||
                (_relaxTgtViaEscape && (isTargetAt(n->x(), n->y(), via->l()) || isTargetAt(n->x(), n->y(), via->u())));
            for (bool lower : {true, false}) {
              auto l = (lower ? via->l() : via->u());
              it = _ltree.find(l);
              if (it != _ltree.end()) {
                Geom::Rect p = (lower ? via->lpad() : via->upad());
                Geom::Rects& nbrs = _viaNbrs; nbrs.clear();
                it->second.search(nbrs, p.bloatby(spacex(l), spacey(l)));
                //p.expand(-std::min(widthy(l), p.width())/2, -std::min(widthx(l), p.height())/2);
                for (auto o : nbrs) {
                  //COUT << "via up pad check: obs_raw=" << o.str() << " pad=" << p.str() << " layer=" << LAYER_NAMES[l] << '\n';
                  o.expand(-widthy(l)/2, -widthx(l)/2);
                  if (relaxThisVia) {
                    o.expand(-std::max(0, spacex(l) - MIN_ESCAPE_SPACE),
                             -std::max(0, spacey(l) - MIN_ESCAPE_SPACE));
                  }
                  //COUT << "  obs_shrunk=" << o.str() << " overlaps=" << o.overlaps(p, true) << '\n';
                  if (padBlocked(o, p, l, n->x(), n->y())) {
                    //COUT << "obs viapad up : " << o.str() << ' ' << p.str() << ' ' << lower << ' ' << LAYER_NAMES[l] << '\n';
                    delete via;
                    via = nullptr;
                    break;
                  }
                }
              }
              if (via == nullptr) break;
            }
          }
          if (via != nullptr && consider(via)) break;
        }
        report();
        via = best;
      }
    }
  } else {
    if (n->z() > _minLayer && !_dnVias[n->z()].empty()) {
      auto belowLayer = _belowViaLayer[n->z()];
      if (belowLayer >= 0) {
        for (auto& v : _dnVias[n->z()]) {
          delete via;
          via = new Via(*v, Geom::Point(n->x(), n->y()));
          auto it = _ltree.find(belowLayer);
          if (it != _ltree.end()) {
            Geom::Rects& nbrs = _viaNbrs; nbrs.clear();
            it->second.search(nbrs, via->bbox().bloatby(_lf.spacex(belowLayer), _lf.spacey(belowLayer)));
            for (auto& o : nbrs) {
              for (auto& c : via->cutRects()) {
                if (o.overlaps(c, false)) {
                  if (inDebugXYBox(n->x(), n->y())) {
                    COUT << "XYDBG isViaValid DOWN cut blocked at (" << n->x() << ',' << n->y() << ") z=" << n->z()
                         << " cutlayer=" << belowLayer << " cut=" << c.str() << " obs=" << o.str() << '\n';
                  }
                  delete via;
                  via = nullptr;
                  break;
                }
              }
              if (via == nullptr) break;
            }
          }
          if (via) {
            for (auto& c : via->cutRects()) {
              if (!cutClearOfSameNet(belowLayer, c)) { delete via; via = nullptr; break; }
            }
          }
          if (via) {
            //COUT << "verifying via : " << via->l() << ',' << via->u() << " lpad : " << via->lpad().str() << " upad : " << via->upad().str() << " cuts : ";
            //for (auto& c : via->cuts()) {
            //    COUT << c.str() << ' ';
            //}
            //COUT << '\n';
            //n->print("verifying : ");
            // See the "up" branch above for why this is computed once per via,
            // covering both pads, rather than per pad/layer.
            const bool relaxThisVia =
                (_relaxSrcViaEscape && (isSourceAt(n->x(), n->y(), via->l()) || isSourceAt(n->x(), n->y(), via->u()))) ||
                (_relaxTgtViaEscape && (isTargetAt(n->x(), n->y(), via->l()) || isTargetAt(n->x(), n->y(), via->u())));
            for (bool lower : {true, false}) {
              auto l = (lower ? via->l() : via->u());
              it = _ltree.find(l);
              if (it != _ltree.end()) {
                Geom::Rect p = (lower ? via->lpad() : via->upad());
                Geom::Rects& nbrs = _viaNbrs; nbrs.clear();
                it->second.search(nbrs, p.bloatby(spacex(l), spacey(l)));
                for (auto o : nbrs) {
                  //COUT << "via down pad check: obs_raw=" << o.str() << " pad=" << p.str() << " layer=" << LAYER_NAMES[l] << '\n';
                  o.expand(-widthy(l)/2, -widthx(l)/2);
                  if (relaxThisVia) {
                    o.expand(-std::max(0, spacex(l) - MIN_ESCAPE_SPACE),
                             -std::max(0, spacey(l) - MIN_ESCAPE_SPACE));
                  }
                  //COUT << "  obs_shrunk=" << o.str() << " overlaps=" << o.overlaps(p, true) << '\n';
                  if (padBlocked(o, p, l, n->x(), n->y())) {
                    if (inDebugXYBox(n->x(), n->y())) {
                      COUT << "XYDBG isViaValid DOWN pad blocked at (" << n->x() << ',' << n->y() << ") z=" << n->z()
                           << " padlayer=" << l << " pad=" << p.str() << " obs(shrunk)=" << o.str() << '\n';
                    }
                    delete via;
                    via = nullptr;
                    break;
                  }
                }
              }
              if (via == nullptr) break;
            }
          }
          if (via != nullptr && consider(via)) break;
        }
        report();
        via = best;
      }
    }
  }
  if (via && !cutsClearOfNet(*via)) {
    delete via;
    via = nullptr;
  }
  return via;
}

bool Router::cutsClearOfNet(const Via& v) const
{
  auto it = _samenet.find(v.c());
  if (it == _samenet.end()) return true;
  for (const auto& c : v.cutRects()) {
    const Geom::Rect halo = c.bloatby(drcSpaceX(v.c()) - 1, drcSpaceY(v.c()) - 1);
    for (const auto& o : it->second) {
      if (!o.contains(c) && halo.overlaps(o, true)) return false;
    }
  }
  return true;
}

Geom::Rects intersectPObstacles(const LayerPolySet& pobs, const LayerPolySet& ptobs,
                                 const int layer, const Geom::Rect& query,
                                 const LayerPolySet* walls)
{
  Geom::Rects hit;
  PolySet q;
  q += PRect(query.xmin(), query.ymin(), query.xmax(), query.ymax());
  for (const LayerPolySet* lps : {&pobs, &ptobs, walls}) {
    if (!lps) continue;
    auto it = lps->find(layer);
    if (it == lps->end()) continue;
    PolySet overlap = q & it->second;
    PRects prects;
    get_rectangles(prects, overlap);
    for (auto& pr : prects) {
      hit.emplace_back(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr));
    }
  }
  return hit;
}

std::vector<ViaEscapeAttempt> Router::diagnoseViaEscape(const Node* n, const bool up) const
{
  std::vector<ViaEscapeAttempt> attempts;
  const auto& vias = up ? _upVias[n->z()] : _dnVias[n->z()];
  if ((up && n->z() >= _maxLayer) || (!up && n->z() <= _minLayer) || vias.empty()) return attempts;
  const auto adjLayer = up ? _aboveViaLayer[n->z()] : _belowViaLayer[n->z()];
  if (adjLayer < 0) return attempts;
  for (auto& v : vias) {
    Via via(*v, Geom::Point(n->x(), n->y()));
    ViaEscapeAttempt att;
    att.lowerLayer = via.l();
    att.upperLayer = via.u();
    att.viaLayer = via.c();
    att.lpad = via.lpad();
    att.upad = via.upad();
    for (auto& c : via.cutRects()) att.cuts.push_back(c);

    bool ok = true;
    // cut-to-obstacle spacing, on the via layer itself
    auto it = _ltree.find(adjLayer);
    if (it != _ltree.end()) {
      Geom::Rects nbrs;
      it->second.search(nbrs, via.bbox().bloatby(_lf.spacex(adjLayer), _lf.spacey(adjLayer)));
      for (auto& c : via.cutRects()) {
        bool cutBlocked = false;
        for (auto& o : nbrs) {
          if (o.overlaps(c, false)) {
            cutBlocked = true;
            break;
          }
        }
        if (!cutBlocked && !cutClearOfSameNet(adjLayer, c)) cutBlocked = true;
        if (cutBlocked) {
          ok = false;
          att.blockedLayer = adjLayer;
          auto obs = intersectPObstacles(_pobstacles, _ptobstacles, adjLayer, c.bloatby(_lf.spacex(adjLayer), _lf.spacey(adjLayer)), &_ptobstaclesNoHole);
          att.blockingObs.insert(att.blockingObs.end(), obs.begin(), obs.end());
        }
      }
    }

    const bool relaxThisVia =
        (_relaxSrcViaEscape && (isSourceAt(n->x(), n->y(), via.l()) || isSourceAt(n->x(), n->y(), via.u()))) ||
        (_relaxTgtViaEscape && (isTargetAt(n->x(), n->y(), via.l()) || isTargetAt(n->x(), n->y(), via.u())));
    for (bool lower : {true, false}) {
      auto l = (lower ? via.l() : via.u());
      auto itp = _ltree.find(l);
      if (itp == _ltree.end()) continue;
      Geom::Rect p = (lower ? via.lpad() : via.upad());
      Geom::Rects nbrs;
      itp->second.search(nbrs, p.bloatby(spacex(l), spacey(l)));
      bool blocked = false;
      for (auto o : nbrs) {
        o.expand(-widthy(l)/2, -widthx(l)/2);
        if (relaxThisVia) {
          o.expand(-std::max(0, spacex(l) - MIN_ESCAPE_SPACE),
                   -std::max(0, spacey(l) - MIN_ESCAPE_SPACE));
        }
        // same rule the router applies, so the dump and the log agree with what
        // actually happened rather than with what used to
        if (padBlocked(o, p, l, n->x(), n->y())) {
          blocked = true;
          break;
        }
      }
      if (blocked) {
        ok = false;
        att.blockedLayer = l;
        auto obs = intersectPObstacles(_pobstacles, _ptobstacles, l, p.bloatby(spacex(l), spacey(l)), &_ptobstaclesNoHole);
        att.blockingObs.insert(att.blockingObs.end(), obs.begin(), obs.end());
      }
    }
    att.accessible = ok;
    attempts.push_back(std::move(att));
  }
  return attempts;
}

void Router::constructVias(const std::map<int, DRC::ViaArray>* ndrvias)
{
  _upVias.clear();
  _upVias.resize(_widthx.size());
  _dnVias.clear();
  _vias.clear();
  _dnVias.resize(_widthx.size());
  for (auto &v : _lf.layers()) {
    if (v->isVia()) {
      auto vl = static_cast<DRC::ViaLayer*>(v);
      auto lp = vl->layers();
      if (lp.first && lp.second) {
        if (ndrvias && ndrvias->find(v->index()) != ndrvias->end()) {
          const auto& va = ndrvias->find(v->index())->second;
          auto via = std::make_shared<Via>(lp.first->index(), lp.second->index(), v->index());
          const auto& wx = va._sw._width.first;
          const auto& wy = va._sw._width.second;
          const auto& sx = va._sw._space.first;
          const auto& sy = va._sw._space.second;
          Geom::Point c(-wx/2, -wy/2);
          if (va._nx > 1) {
            c.x() = -((va._nx - 1) * (wx + sx) + wx)/2;
          }
          if (va._ny > 1) {
            c.y() = -((va._ny - 1) * (wy + sy) + wy)/2;
          }
          via->addCuts(c, wx, wy, va._nx, va._ny, sx, sy);
          Geom::Rect cbbox = via->bbox();
          auto lx = cbbox.width() + 2 * vl->coverlx();
          auto ly = cbbox.height() + 2 * vl->coverly();
          auto ux = cbbox.width() + 2 * vl->coverux();
          auto uy = cbbox.height() + 2 * vl->coveruy();
          via->setLB(Geom::Rect(-lx/2, -ly/2, lx/2, ly/2));
          via->setUB(Geom::Rect(-ux/2, -uy/2, ux/2, uy/2));
          _vias.push_back(via);
          _upVias[lp.first->index()].push_back(via);
          _dnVias[lp.second->index()].push_back(via);
        } else {
          auto vas = vl->viaArray();
          if (vas.empty()) {
            auto via = std::make_shared<Via>(lp.first->index(), lp.second->index(), v->index());
            auto wx = vl->widthx(), wy = vl->widthy();
            auto lx = wx + 2 * vl->coverlx();
            auto ly = wy + 2 * vl->coverly();
            auto ux = wx + 2 * vl->coverux();
            auto uy = wy + 2 * vl->coveruy();
            via->setLB(Geom::Rect(-lx/2, -ly/2, lx/2, ly/2));
            via->setUB(Geom::Rect(-ux/2, -uy/2, ux/2, uy/2));
            via->addCuts(Geom::Point(-wx/2, -wy/2), wx, wy);
            _vias.push_back(via);
            _upVias[lp.first->index()].push_back(via);
            _dnVias[lp.second->index()].push_back(via);
            if (_viaRotate && (lx != ly || ux != uy)) {   // the same via turned 90 degrees: enclosures swap sides
              auto rot = std::make_shared<Via>(lp.first->index(), lp.second->index(), v->index());
              rot->setLB(Geom::Rect(-ly/2, -lx/2, ly/2, lx/2));
              rot->setUB(Geom::Rect(-uy/2, -ux/2, uy/2, ux/2));
              rot->addCuts(Geom::Point(-wy/2, -wx/2), wy, wx);
              _vias.push_back(rot);
              _upVias[lp.first->index()].push_back(rot);
              _dnVias[lp.second->index()].push_back(rot);
            }
          } else {
            for (auto& va : vas) {
              auto via = std::make_shared<Via>(lp.first->index(), lp.second->index(), v->index());
              const auto& wx = va._sw._width.first;
              const auto& wy = va._sw._width.second;
              const auto& sx = va._sw._space.first;
              const auto& sy = va._sw._space.second;
              Geom::Point c(-wx/2, -wy/2);
              if (va._nx > 1) {
                c.x() = -((va._nx - 1) * (wx + sx) + wx)/2;
              }
              if (va._ny > 1) {
                c.y() = -((va._ny - 1) * (wy + sy) + wy)/2;
              }
              via->addCuts(c, wx, wy, va._nx, va._ny, sx, sy);
              Geom::Rect cbbox = via->bbox();
              auto lx = cbbox.width() + 2 * va.coverlx();
              auto ly = cbbox.height() + 2 * va.coverly();
              auto ux = cbbox.width() + 2 * va.coverux();
              auto uy = cbbox.height() + 2 * va.coveruy();
              via->setLB(Geom::Rect(-lx/2, -ly/2, lx/2, ly/2));
              via->setUB(Geom::Rect(-ux/2, -uy/2, ux/2, uy/2));
              _vias.push_back(via);
              _upVias[lp.first->index()].push_back(via);
              _dnVias[lp.second->index()].push_back(via);
            }
          }
        }
      }
    }
  }

  for (auto& v : _vias) {
    if (verboseAt(LogLevel::NET)) COUT << "via : " << v->str() << '\n';
  }

  for (int z = _minLayer; z < _maxLayer; ++z) {
    if (_upVias[z].empty()) continue;
    const Via* v = _upVias[z][0].get();
    const auto& lp = v->lpad();
    const auto& up = v->upad();
    const CostType lo = std::min(_cf.hcost(z),     _cf.vcost(z));
    const CostType hi = std::min(_cf.hcost(z + 1), _cf.vcost(z + 1));
    const int lex = std::max(0, std::max(lp.width(), lp.height()) - widthx(z));
    const int uex = std::max(0, std::max(up.width(), up.height()) - widthx(z + 1));
    CostType extra = 0;
    if (lo < COST_MAX) extra += lo * lex;
    if (hi < COST_MAX) extra += hi * uex;
    if (extra > 0) {
      _cf.addViaPadCost(z, z + 1, extra);
      if (verboseLog()) COUT << "via pad cost : layers " << z << '-' << (z + 1)
           << " pads " << lp.str() << ' ' << up.str()
           << " -> +" << extra << '\n';
    }
  }
}

void Router::writeLEF(const std::string& prefix, const Geom::LayerRects* sol) const
{
  auto name(prefix + "_" + _modname + "_" + _name);
  std::replace(name.begin(), name.end(), '/', '+');
  COUT_AT(LogLevel::NET) << "writing LEF file : " << name << ".lef\n";
  std::ofstream ofs(name + (sol ? "_sol.lef" : ".lef"));
  if (ofs.is_open()) {
    ofs << "MACRO " << name << "\n";
    ofs << "  UNITS\n    DISTANCE MICRONS " << _uu << ";\n  END UNITS\n";
    ofs << "  ORIGIN "  << _bbox.xmin()  << ' ' << _bbox.ymin() << " ;\n";
    ofs << "  FOREIGN " << name << ' '  << (1.*_bbox.xmin()/_uu) << ' ' << (1.*_bbox.ymin()/_uu) << " ;\n";
    ofs << "  SIZE "    << (1.*_bbox.width()/_uu) << " BY " << (1.* _bbox.height()/_uu) << " ;\n";
    ofs << "    PIN SRC\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
    for (auto& l : _sourceshapes) {
      ofs << "        LAYER " << LAYER_NAMES[l.first] << "_SRC ;\n";
      for (auto& r : l.second) {
        ofs << "          RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
      }
    }
    ofs << "      END\n    END SRC\n";
    ofs << "    PIN TGT\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
    for (auto& l : _targetshapes) {
      ofs << "      LAYER " << LAYER_NAMES[l.first] << "_TGT ;\n";
      for (auto& r : l.second) {
        ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
      }
    }
    ofs << "      END\n    END TGT\n";
    ofs << "    PIN SRCNODES\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
    for (auto& s : _sources) {
      ofs << "        LAYER " << LAYER_NAMES[s->z()] << "_SRC ;\n";
      ofs << "          RECT " << (1.*(s->x() - 10)/_uu) << ' ' << (1.*(s->y() - 10)/_uu) << ' ' << (1.*(s->x() + 10)/_uu) << ' ' << (1.*(s->y() + 10)/_uu) << " ;\n";
    }
    ofs << "      END\n    END SRCNODES\n";
    ofs << "    PIN TGTNODES\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
    for (auto& s : _targets) {
      ofs << "        LAYER " << LAYER_NAMES[s->z()] << "_TGT ;\n";
      ofs << "          RECT " << (1.*(s->x() - 10)/_uu) << ' ' << (1.*(s->y() - 10)/_uu) << ' ' << (1.*(s->x() + 10)/_uu) << ' ' << (1.*(s->y() + 10)/_uu) << " ;\n";
    }
    ofs << "      END\n    END TGTNODES\n";
    auto emitViaAttempts = [&](const NodeSet& nodes, const char* srcOrTgt) {
      int idx = 0;
      for (auto& n : nodes) {
        for (bool up : {true, false}) {
          auto attempts = diagnoseViaEscape(n, up);
          if (attempts.empty()) continue;
          const bool allBlocked = std::all_of(attempts.begin(), attempts.end(),
              [](const ViaEscapeAttempt& a) { return !a.accessible; });
          if (!allBlocked) continue;
          int viaNum = 1;
          for (auto& att : attempts) {
            std::string viaSuffix = "_" + std::to_string(viaNum);
            std::string pinName = "BLOCKED_VIA_" + std::string(srcOrTgt) + "_" + std::to_string(idx)
                                 + "_" + (up ? "UP" : "DN") + viaSuffix;
            ofs << "    PIN " << pinName << "\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
            ofs << "        LAYER VIA_" << LAYER_NAMES[att.lowerLayer] << viaSuffix << " ;\n";
            ofs << "          RECT " << (1.*att.lpad.xmin()/_uu) << ' ' << (1.*att.lpad.ymin()/_uu) << ' '
                << (1.*att.lpad.xmax()/_uu) << ' ' << (1.*att.lpad.ymax()/_uu) << " ;\n";
            ofs << "        LAYER VIA_" << LAYER_NAMES[att.upperLayer] << viaSuffix << " ;\n";
            ofs << "          RECT " << (1.*att.upad.xmin()/_uu) << ' ' << (1.*att.upad.ymin()/_uu) << ' '
                << (1.*att.upad.xmax()/_uu) << ' ' << (1.*att.upad.ymax()/_uu) << " ;\n";
            if (!att.cuts.empty() && att.viaLayer >= 0 && static_cast<size_t>(att.viaLayer) < LAYER_NAMES.size()) {
              ofs << "        LAYER VIA_" << LAYER_NAMES[att.viaLayer] << viaSuffix << " ;\n";
              for (auto& c : att.cuts) {
                ofs << "          RECT " << (1.*c.xmin()/_uu) << ' ' << (1.*c.ymin()/_uu) << ' '
                    << (1.*c.xmax()/_uu) << ' ' << (1.*c.ymax()/_uu) << " ;\n";
              }
            }
            ofs << "      END\n    END " << pinName << "\n";
            if (!att.blockingObs.empty() && att.blockedLayer >= 0) {
              std::string drcName = "DRC_" + pinName;
              ofs << "    PIN " << drcName << "\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
              ofs << "        LAYER VIA_" << LAYER_NAMES[att.blockedLayer] << "_DRC" << viaSuffix << " ;\n";
              for (auto& o : att.blockingObs) {
                ofs << "          RECT " << (1.*o.xmin()/_uu) << ' ' << (1.*o.ymin()/_uu) << ' '
                    << (1.*o.xmax()/_uu) << ' ' << (1.*o.ymax()/_uu) << " ;\n";
              }
              ofs << "      END\n    END " << drcName << "\n";
            }
            ++viaNum;
          }
        }
        ++idx;
      }
    };
    emitViaAttempts(_sources, "SRC");
    emitViaAttempts(_targets, "TGT");
    if (sol) {
      ofs << "    PIN SOL\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
      for (auto& l : *sol) {
        ofs << "        LAYER " << LAYER_NAMES[l.first] << "_SOL ;\n";
        for (auto& r : l.second) {
          ofs << "          RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
        }
      }
      ofs << "      END\n    END SOL\n";
    }
    ofs << "    PIN GRID\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
    for (auto vert : {true, false}) {
      for (unsigned l = 0; l < _hanangridh.size(); ++l) {
        ofs << "        LAYER " << LAYER_NAMES[l] << "_GRID ;\n";
        for (auto& pos : (vert ? _hanangridv[l] : _hanangridh[l])) {
          for (auto& r : pos.second) {
            if (vert) {
              ofs << "          RECT " << (1.*(pos.first - 1)/_uu) << ' ' << (1.*r.first/_uu) << ' ' << (1.*(pos.first + 1)/_uu) << ' ' << (1.*r.second/_uu) << " ;\n";
            } else {
              ofs << "          RECT " << (1.*r.first/_uu) << ' ' << (1.*(pos.first - 1)/_uu) << ' ' << (1.*r.second/_uu) << ' ' << (1.*(pos.first + 1)/_uu) << " ;\n";
            }
          }
        }
      }
    }
    ofs << "      END\n    END GRID\n";
    std::map<int, Geom::Rects> exploredByLayer;
    for (auto& e : _exploredEdges) {
      const int x = e[0], y = e[1], z = e[2], px = e[3], py = e[4], pz = e[5];
      if (z == pz) {
        const int xlo = std::min(x, px), xhi = std::max(x, px);
        const int ylo = std::min(y, py), yhi = std::max(y, py);
        if (xlo == xhi) {
          exploredByLayer[z].emplace_back(xlo - 1, ylo, xhi + 1, yhi);
        } else {
          exploredByLayer[z].emplace_back(xlo, ylo - 1, xhi, yhi + 1);
        }
      } else {
        exploredByLayer[z].emplace_back(x - 5, y - 5, x + 5, y + 5);
      }
    }
    for (auto& l : exploredByLayer) {
      if (l.first < 0 || static_cast<size_t>(l.first) >= LAYER_NAMES.size()) continue;
      ofs << "    PIN EXPLORED_GRIDS_" << LAYER_NAMES[l.first] << "\n      DIRECTION INOUT ;\n      USE SIGNAL ;\n      PORT\n";
      ofs << "        LAYER " << LAYER_NAMES[l.first] << "_EXPLORED ;\n";
      for (auto& r : l.second) {
        ofs << "          RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' '
          << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
      }
      ofs << "      END\n    END EXPLORED_GRIDS_" << LAYER_NAMES[l.first] << "\n";
    }
    ofs << "    OBS\n";
    if (!_tobstacles.empty() || !_obstacles.empty()) {
      for (auto temp : {true, false}) {
        for (auto& l : (temp ? _tobstacles : _obstacles)) {
          ofs << "      LAYER " << LAYER_NAMES[l.first] << " ;\n";
          for (auto& r : l.second) {
            ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
          }
        }
      }
    }
    if (!_ptobstacles.empty() || !_pobstacles.empty() || !_ptobstaclesNoHole.empty()) {
      for (int which : {0, 1, 2}) {
        for (auto& l : (which == 0 ? _ptobstacles : which == 1 ? _pobstacles : _ptobstaclesNoHole)) {
          ofs << "      LAYER " << LAYER_NAMES[l.first] << "_p ;\n";
          PRects prects;
          get_rectangles(prects, l.second);
          for (auto& pr : prects) {
            Geom::Rect r(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr));
            ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
          }
        }
      }
    }
    ofs << "      LAYER BBOX ;\n";
    ofs << "        RECT " << (1.*_bbox.xmin()/_uu) << ' ' << (1.*_bbox.ymin()/_uu) << ' ' << (1.*_bbox.xmax()/_uu) << ' ' << (1.*_bbox.ymax()/_uu) << " ;\n";
    ofs << "    END\n";
    ofs << "END " << name << "\nEND LIBRARY\n";
  }
}

}
