// Pin-to-pin length of a routed net along its metal, against the NDR "lengths" targets.
#include <climits>
#include <queue>
#include "Placement.h"

namespace Placement {

namespace {
struct Metal { int z; Geom::Rect r; };
struct Joint { long x, y; std::vector<size_t> metals; };   // a point the metals listed share

int longAxis(const Geom::Rect& r) { return r.width() > r.height() ? 1 : (r.width() < r.height() ? 2 : 0); }
long midx(const Geom::Rect& r) { return (static_cast<long>(r.xmin()) + r.xmax()) / 2; }
long midy(const Geom::Rect& r) { return (static_cast<long>(r.ymin()) + r.ymax()) / 2; }
bool touch(const Geom::Rect& a, const Geom::Rect& b)
{
  return a.xmin() <= b.xmax() && b.xmin() <= a.xmax() && a.ymin() <= b.ymax() && b.ymin() <= a.ymax();
}

// Where the centrelines of two touching shapes meet: on the centreline of each one that has a long axis.
void meet(const Geom::Rect& a, const Geom::Rect& b, long& x, long& y)
{
  x = (static_cast<long>(std::max(a.xmin(), b.xmin())) + std::min(a.xmax(), b.xmax())) / 2;
  y = (static_cast<long>(std::max(a.ymin(), b.ymin())) + std::min(a.ymax(), b.ymax())) / 2;
  for (const auto* r : {&b, &a}) {
    if (longAxis(*r) == 1) y = midy(*r);
    else if (longAxis(*r) == 2) x = midx(*r);
  }
}
}

long Net::pathLength(const Pin* a, const Pin* b, const DRC::LayerInfo& lf) const
{
  // the pins as placed: routing merges the wires into the ports
  Geom::LayerRects pinshapes[2];
  const Pin* ends[2] = {a, b};
  for (int e : {0, 1})
    for (const auto* port : ends[e]->ports()) {
      const Geom::LayerRects* shapes = &port->shapes();
      for (auto& ps : _pinSnapshot) if (ps.first == port) shapes = &ps.second;
      for (auto& l : *shapes) pinshapes[e][l.first].insert(pinshapes[e][l.first].end(), l.second.begin(), l.second.end());
    }
  std::vector<Metal> metals;
  std::vector<Joint> joints;
  const auto& layers = lf.layers();
  for (auto& l : _routeshapeswithpins) {
    if (l.first < 0 || l.first >= static_cast<int>(layers.size()) || layers[l.first]->isVia()) continue;
    for (auto& r : l.second) metals.push_back(Metal{l.first, r});
  }
  for (size_t i = 0; i < metals.size(); ++i)
    for (size_t j = i + 1; j < metals.size(); ++j) {
      if (metals[i].z != metals[j].z || !touch(metals[i].r, metals[j].r)) continue;
      Joint t{0, 0, {i, j}};
      meet(metals[i].r, metals[j].r, t.x, t.y);
      joints.push_back(t);
    }
  auto addPoint = [&](const long x, const long y, const std::vector<int>& zs) {
    Joint t{x, y, {}};
    for (size_t i = 0; i < metals.size(); ++i)
      if (std::find(zs.begin(), zs.end(), metals[i].z) != zs.end() && x >= metals[i].r.xmin() && x <= metals[i].r.xmax()
          && y >= metals[i].r.ymin() && y <= metals[i].r.ymax()) t.metals.push_back(i);
    joints.push_back(t);
  };
  for (auto& l : _routeshapeswithpins) {
    if (l.first < 0 || l.first >= static_cast<int>(layers.size()) || !layers[l.first]->isVia()) continue;
    const auto& lu = static_cast<const DRC::ViaLayer*>(layers[l.first])->layers();
    if (!lu.first || !lu.second) continue;
    for (auto& r : l.second) addPoint(midx(r), midy(r), {lu.first->index(), lu.second->index()});
  }
  const size_t first[2] = {joints.size(), joints.size() + [&] {
    size_t n = 0;
    for (auto& l : pinshapes[0]) if (!layers[l.first]->isVia()) n += l.second.size();
    return n; }()};
  for (int e : {0, 1})
    for (auto& l : pinshapes[e]) {
      if (layers[l.first]->isVia()) continue;
      for (auto& r : l.second) addPoint(midx(r), midy(r), {l.first});
    }
  std::vector<std::vector<size_t>> on(metals.size());        // the joints on each metal
  for (size_t j = 0; j < joints.size(); ++j) for (auto m : joints[j].metals) on[m].push_back(j);
  std::vector<long> dist(joints.size(), LONG_MAX);
  typedef std::pair<long, size_t> Item;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> q;
  for (size_t j = first[0]; j < first[1]; ++j) { dist[j] = 0; q.push(Item(0, j)); }
  while (!q.empty()) {
    const Item it = q.top();
    q.pop();
    const size_t j = it.second;
    if (it.first > dist[j]) continue;
    if (j >= first[1]) return it.first;
    for (auto m : joints[j].metals)
      for (auto k : on[m]) {
        const long d = it.first + std::abs(joints[j].x - joints[k].x) + std::abs(joints[j].y - joints[k].y);
        if (d < dist[k]) { dist[k] = d; q.push(Item(d, k)); }
      }
  }
  return -1;
}

std::pair<int, int> Module::checkLengths(const DRC::LayerInfo& lf) const
{
  int checked = 0, off = 0;
  for (auto& n : _nets)
    for (auto& rule : n.second.lengthRules()) {
      const Pin *from = nullptr, *to = nullptr;
      const auto& pins = n.second.pins();
      if (rule.from.empty() && pins.size() == 2) {
        from = *pins.begin();
        to = *pins.rbegin();
      }
      for (auto* p : pins) {
        if (!rule.from.empty() && p->name() == rule.from) from = p;
        if (!rule.to.empty() && p->name() == rule.to) to = p;
      }
      ++checked;
      COUT << "LENGTH NET " << _name << ' ' << n.first;
      if (!from || !to) {
        ++off;
        COUT << " : NOT CHECKED, ";
        if (rule.from.empty()) COUT << "the net has " << pins.size() << " pins: name \"from\" and \"to\"\n";
        else COUT << "no pin " << (from ? rule.to : rule.from) << " on this net\n";
        continue;
      }
      COUT << ' ' << from->name() << " -> " << to->name() << " : ";
      const long len = n.second.pathLength(from, to, lf);
      if (len < 0) {
        ++off;
        COUT << "OPEN target=" << rule.target << '\n';
        continue;
      }
      const bool ok = std::abs(len - rule.target) <= rule.tolerance;
      if (!ok) ++off;
      COUT << len << " target=" << rule.target << " tolerance=" << rule.tolerance << " diff=" << (len - rule.target)
           << (ok ? " OK" : " OFF TARGET") << '\n';
    }
  return std::make_pair(checked, off);
}

}
