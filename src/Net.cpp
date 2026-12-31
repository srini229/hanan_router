#include <functional>
#include <numeric>
#include "Util.h"
#include "Placement.h"
#include "Router.h"
#include "borah.h"
#include <mutex>

using namespace boost::polygon::operators;
static const int RSMT_CORRIDOR_PITCHES = 4;
static const int RSMT_EDGE_WIDTH = 5;   // drawn width of the corridor outline
// wall segments overlap at corners so a trim cannot split the ring
static const int RSMT_WALL_OVERLAP = RSMT_EDGE_WIDTH * 8;

#include <algorithm>
#include <mutex>

namespace Placement {

namespace {
// filled only for nets whose NDR sets cap_critical or avoid; an empty map allocates nothing
std::map<const Net*, NetCoupling>& couplings()
{
  static std::map<const Net*, NetCoupling> m;
  return m;
}
const NetCoupling& couplingOf(const Net* n)
{
  static const NetCoupling none;
  auto& m = couplings();
  auto it = m.find(n);
  return it == m.end() ? none : it->second;
}
}

void Net::setCapWeight(const double w) { couplings()[this].capWeight = w; }
double Net::capWeight() const { return couplingOf(this).capWeight; }
void Net::setAvoid(const std::vector<std::string>& names, const int dist, const double weight)
{
  auto& c = couplings()[this];
  c.avoidNames = names; c.avoidDist = dist; c.avoidWeight = weight;
}
const std::vector<std::string>& Net::avoidNames() const { return couplingOf(this).avoidNames; }
void Net::setAggressors(const std::vector<const Net*>& a)
{
  if (a.empty() && !couplings().count(this)) return;
  couplings()[this].aggressors = a;
}
const std::vector<const Net*>& Net::aggressors() const { return couplingOf(this).aggressors; }
int Net::avoidDist() const { return couplingOf(this).avoidDist; }
double Net::avoidWeight() const { return couplingOf(this).avoidWeight; }

PortPairs Net::reorderPorts() const
{
  PortCVec ports;
  for (auto virt : {true, false}) {
    auto& pins = virt ? _vpins : _pins;
    for (auto& p : pins) {
      ports.insert(ports.end(), p->ports().begin(), p->ports().end());
    }
  }
  PortPairs porder;
  // Need at least 2 ports to form any pair; e.g. a net whose other pin(s)
  // contributed zero ports (LEF PIN with no PORT geometry) can leave exactly
  // one port here, which the pairwise-distance loop below can't process.
  if (ports.size() < 2) return porder;
  std::sort(ports.begin(), ports.end(),
      [](const Port* p1, const Port* p2) -> bool
      {
      const auto& b1 = p1->bbox();
      const auto& b2 = p2->bbox();
      if (b1.halfpm() == b2.halfpm()) {
      if (b1.ymin() == b2.ymin()) {
      if (b1.xmin() == b2.xmin()) return p1->name() < p2->name();  // stable tie-break: ports
      return b1.xmin() > b2.xmin();                                // are gathered from a
      }                                                            // pointer-ordered set, so a
      return b1.ymin() > b2.ymin();                                // unique-name fallback keeps
      }                                                            // the route order deterministic
      return b1.halfpm() > b2.halfpm();                            // across builds/runs.
      }
      );
  std::vector< std::vector<double> > portpairdist(ports.size(), std::vector<double>(ports.size(), 0));
  double mindist{1e30};
  int idx1{-1}, idx2{-1};
  Geom::Rect netbbox;
  for (auto& p : ports) {
    netbbox.merge(p->bbox());
  }
  double nethpwl{(netbbox.width() + netbbox.height()) * 1.};
  if (nethpwl < 1.0) nethpwl = 1.0;  // guard against zero-area bbox (division by zero)
  for (unsigned i = 0; i < ports.size(); ++i) {
    auto& p1 = ports[i];
    auto& s1 = p1->shapes();
    for (unsigned j = i + 1; j < ports.size(); ++j) {
      auto& p2 = ports[j];
      double dist{1.e30};// = Geom::Dist(p1->bbox(), p2->bbox()) / nethpwl;
      auto& s2 = p2->shapes();
      for (auto& l1 : s1) {
        for (auto& r1 : l1.second) {
          for (auto& l2 : s2) {
            for (auto& r2 : l2.second) {
              dist = std::min(Geom::Dist(r1, r2)/nethpwl + std::abs(l1.first - l2.first) * 0.03, dist);
              /*if (ports[i]->isVirtualPort() || ports[j]->isVirtualPort()) {
                COUT << ports[i]->name() << ' ' << ports[j]->name() << ' ' <<  Geom::Dist(r1, r2) << ' ' << l1.first << ' ' << l2.first << ' ' << r1.str() << ' ' << r2.str() << ' ' << dist << '\n';
              }*/
            }
          }
        }
      }
      /*for (auto& l1 : s1) {
        auto its2 = s2.find(l1.first);
        if (its2 != s2.end()) {
          for (auto& r1 : l.second) {
            for (auto& r2 : its2->second) {
              dist = std::min(Geom::Dist(r1, r2)/nethpwl, dist);
            }
          }
        }
      }*/
      if (ports[i]->isVirtualPort() || ports[j]->isVirtualPort()) dist /= 10;
      portpairdist[i][j] = dist;
      portpairdist[j][i] = dist;
      if (verboseLog()) COUT << "ports dist : " << ports[i]->name() << ' ' << ports[j]->name() << ' ' << dist << '\n';
      if (mindist > dist) {
        mindist = dist;
        idx1 = static_cast<int>(std::min(i, j));
        idx2 = static_cast<int>(std::max(i, j));
      } else if (mindist == dist) {
        if (idx1 > static_cast<int>(i)) {
          idx1 = static_cast<int>(std::min(i, j));
          idx2 = static_cast<int>(std::max(i, j));
        }
      }
    }
  }
  // Guard: if no valid pair was found (all port pairs had no common-layer shapes),
  // there is nothing to route — return an empty order rather than crashing.
  if (idx1 < 0 || idx2 < 0) return porder;
  std::vector<std::pair<int, int>> primorder;
  primorder.reserve(ports.size() - 1);
  primorder.push_back(std::make_pair(idx1, idx2));
  if (verboseAt(LogLevel::NET)) COUT << "ports to route order : " << ports[idx1]->name() << ' ' << ports[idx2]->name() << '\n';
  std::vector<int> selected(ports.size(), 0);
  selected[idx1] = 1;
  selected[idx2] = 1;
  while (primorder.size() < ports.size() - 1) {
    double mindist{1e30};
    int minidx2 = -1, minidx1 = -1;
    for (int i = 0; i < static_cast<int>(ports.size()); ++i) {
      if (!selected[i]) continue;
      for (int j = 0; j < static_cast<int>(ports.size()); ++j) {
        if (!selected[j] && portpairdist[i][j] < mindist) {
          mindist = portpairdist[i][j];
          minidx1 = i;
          minidx2 = j;
        }
      }
    }
    if (minidx2 >= 0) {
      primorder.push_back(std::make_pair(minidx1, minidx2));
      if (verboseAt(LogLevel::NET)) COUT << "ports to route order : " << ports[minidx1]->name() << ' ' << ports[minidx2]->name() << '\n';
      selected[minidx2] = 1;
    }
  }

  std::sort(primorder.begin(), primorder.end(), [&portpairdist](const std::pair<int, int>& a, const std::pair<int, int>& b) -> bool
      { return portpairdist[a.first][a.second] < portpairdist[b.first][b.second]; });

  
  for (auto& pp : primorder) porder.emplace_back(ports[pp.first], ports[pp.second]);

  return porder;
}

PortPairs Net::clockRouteOrder() const
{
  PortPairs porder;
  COUT_AT(LogLevel::NET) << "clock net : " << _name << " with driver : " << _driver << '\n';
  const Pin* driver {nullptr};
  for (auto& p : _pins) {
    if (p->name() == _driver) {
      driver = p;
      break;
    }
  }
  if (driver != nullptr && !driver->ports().empty()) {
    for (unsigned j = 1; j < driver->ports().size(); ++j) {
      porder.push_back(std::make_pair(driver->ports()[0], driver->ports()[j]));
    }
    for (auto virt : {true, false}) {
      auto& pins = virt ? _vpins : _pins;
      for (auto& p : pins) {
        if (p == driver) continue;
        else {
          for (auto& port : p->ports()) {
            porder.push_back(std::make_pair(driver->ports()[0], port));
          }
        }
      }
    }
  }
  std::sort(porder.begin(), porder.end(),
      [](const PortPair& p1, const PortPair& p2) -> bool
      { return Geom::Dist(p1.first->bbox(), p1.second->bbox()) > Geom::Dist(p2.first->bbox(), p2.second->bbox()); }
      );
  for (auto& p : porder) {
    if (verboseAt(LogLevel::NET)) COUT << "ports to route order : " << p.first->name() << ' ' << p.second->name() << ' ' << Geom::Dist(p.first->bbox(), p.second->bbox()) << '\n';
  }
  return porder;
}


static Geom::Rects outlineBoxes(const Geom::Rects& region, const int w, int* nholes = nullptr,
                                const int grid = 0)
{
  Geom::Rects edges;
  if (region.empty()) return edges;
  PolySet ps;
  for (const auto& r : region) ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
  PPolyWHs polys;
  ps.get(polys);
  // Straddles the edge: w/2 out, the rest in. On a manufacturing grid both
  // halves round up to whole grid steps -- a 5-wide wall split 2/3 put its
  // sides 2-3 units off sky130's 5 nm grid, every grid line derived from it
  // inherited that, and routed wires came out off-grid (KLayout x.1b).
  int lo = w / 2, hi = w - lo;
  if (grid > 1) {
    lo = std::max(grid, (lo + grid - 1) / grid * grid);
    hi = std::max(grid, (hi + grid - 1) / grid * grid);
  }
  auto wall = [&](auto first, auto last) {
    std::vector<Geom::Point> pts;
    for (auto it = first; it != last; ++it) {
      pts.emplace_back(static_cast<int>(bp::x(*it)), static_cast<int>(bp::y(*it)));
    }
    for (size_t i = 0; i < pts.size(); ++i) {
      const auto& a = pts[i];
      const auto& b = pts[(i + 1) % pts.size()];
      if (a.y() == b.y()) {
        edges.emplace_back(std::min(a.x(), b.x()) - RSMT_WALL_OVERLAP, a.y() - lo,
                           std::max(a.x(), b.x()) + RSMT_WALL_OVERLAP, a.y() + hi);
      } else if (a.x() == b.x()) {
        edges.emplace_back(a.x() - lo, std::min(a.y(), b.y()) - RSMT_WALL_OVERLAP,
                           a.x() + hi, std::max(a.y(), b.y()) + RSMT_WALL_OVERLAP);
      }
    }
  };
  for (const auto& poly : polys) {
    wall(poly.begin(), poly.end());
    for (auto ith = poly.begin_holes(); ith != poly.end_holes(); ++ith) {
      wall(ith->begin(), ith->end());
      if (nholes) ++*nholes;
    }
  }
  return edges;
}

Geom::Rects Net::rsmtCorridor(const int margin) const
{
  Geom::Rects corridor;
  std::vector<Geom::Rect> boxes;
  for (auto virt : {true, false}) {
    for (auto& p : (virt ? _vpins : _pins)) {
      Geom::Rect b;
      for (auto& port : p->ports()) if (port->bbox().valid()) b.merge(port->bbox());
      if (b.valid()) boxes.push_back(b);
    }
  }
  if (boxes.empty()) return corridor;
  for (auto& b : boxes) corridor.push_back(b.bloatby(margin, margin));
  if (boxes.size() < 2) return corridor;

  auto band = [&](const int x1, const int y1, const int x2, const int y2) {
    corridor.emplace_back(std::min(x1, x2) - margin, y1 - margin,
                          std::max(x1, x2) + margin, y1 + margin);
    corridor.emplace_back(x2 - margin, std::min(y1, y2) - margin,
                          x2 + margin, std::max(y1, y2) + margin);
  };

  if (_corridorTopology.size() >= 2) {
    // drawn waypoints replace the Steiner tree; pins already have their own bubbles
    for (size_t i = 0; i + 1 < _corridorTopology.size(); ++i) {
      band(_corridorTopology[i].first, _corridorTopology[i].second,
           _corridorTopology[i + 1].first, _corridorTopology[i + 1].second);
    }
  } else {
    std::vector<rsmt::Rect> terms;
    terms.reserve(boxes.size());
    for (auto& b : boxes) {
      terms.push_back(rsmt::Rect(b.xmin(), b.ymin(), b.xmax(), b.ymax()));
    }
    const rsmt::BorahTree t = rsmt::BorahOwens(terms);
    _rsmtlen = static_cast<long>(t.length);
    _mstlen = static_cast<long>(t.mst_length);
    for (const auto& ep : t.edge_pts) {
      band(static_cast<int>(ep.first.x), static_cast<int>(ep.first.y),
           static_cast<int>(ep.second.x), static_cast<int>(ep.second.y));
    }
  }

  PolySet ps;
  for (const auto& r : corridor) ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
  PRects merged;
  get_rectangles(merged, ps);
  Geom::Rects out;
  out.reserve(merged.size());
  for (const auto& m : merged) out.emplace_back(bp::xl(m), bp::yl(m), bp::xh(m), bp::yh(m));
  return out;
}

Geom::LayerRects Net::ownMetalShapes() const
{
  // Seed from all of this net's metal -- its pins and anything already routed.
  Geom::LayerRects pinshapes;
  for (auto virt : {true, false}) {
    for (auto& p : (virt ? _vpins : _pins)) {
      for (auto& port : p->ports()) {
        for (auto& l : port->shapes()) {
          for (auto& r : l.second) pinshapes[l.first].push_back(r);
        }
      }
    }
  }
  for (const auto& l : _routeshapeswithpins) {
    for (const auto& r : l.second) pinshapes[l.first].push_back(r);
  }
  return pinshapes;
}

Geom::LayerRects Net::trimWallToOwnMetal(const Geom::LayerRects& wall) const
{
  const Geom::LayerRects pinshapes = ownMetalShapes();
  Geom::LayerRects kept;
  for (const auto& lo : wall) {
    const auto ip = pinshapes.find(lo.first);
    if (ip == pinshapes.end() || lo.second.empty()) { kept[lo.first] = lo.second; continue; }
    PolySet pins, wallps;
    for (const auto& r : ip->second) pins.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    for (const auto& r : lo.second)  wallps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    wallps -= pins;
    PRects krects;
    get_rectangles(krects, wallps);
    auto& out = kept[lo.first];
    out.reserve(krects.size());
    for (const auto& k : krects) out.emplace_back(bp::xl(k), bp::yl(k), bp::xh(k), bp::yh(k));
  }
  return kept;
}

Geom::LayerRects Net::dropSameNetObstacles(const Geom::LayerRects& obs) const
{
  Geom::LayerRects kept;
  const Geom::LayerRects pinshapes = ownMetalShapes();
  for (const auto& lo : obs) {
    const auto ip = pinshapes.find(lo.first);
    if (ip == pinshapes.end() || lo.second.empty()) { kept[lo.first] = lo.second; continue; }
    PolySet pins, obsps;
    for (const auto& r : ip->second) pins.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    for (const auto& r : lo.second)  obsps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    PolySet all(pins);
    all += obsps;
    PPolys polys;
    all.get(polys);                       // connected components of pin+obstacle metal
    PolySet connected;
    for (const auto& poly : polys) {
      PolySet P;
      P.insert(poly);
      PolySet touch(P);
      touch &= pins;
      PRects probe;
      get_rectangles(probe, touch);
      if (!probe.empty()) connected += P;  // this polygon contains one of our pins
    }
    PolySet keep(obsps);
    keep -= connected;
    PRects krects;
    get_rectangles(krects, keep);
    auto& out = kept[lo.first];
    out.reserve(krects.size());
    for (const auto& k : krects) out.emplace_back(bp::xl(k), bp::yl(k), bp::xh(k), bp::yh(k));
    const size_t dropped = lo.second.size() ? (lo.second.size() - std::min(lo.second.size(), out.size())) : 0;
    if (!krects.empty() || !lo.second.empty()) {
      if (out.size() != lo.second.size() && verboseAt(LogLevel::NET)) {
        COUT << "same-net trace : net " << _name << " layer " << lo.first << " : "
             << lo.second.size() << " obstacle(s) -> " << out.size()
             << " after dropping metal continuous with our own pins";
        if (dropped) COUT << " (" << dropped << " fewer)";
        COUT << '\n';
      }
    }
  }
  return kept;
}

// Metal wider than a layer's "WideSpacing" width, both ways, keeps more than the wire's own spacing: the shapes of other
// nets are merged, opened by that width to leave their wide parts, and those are grown by the difference. The router
// keeps its own spacing from what this returns. A pin of this net already closer than the rule keeps a way out: the
// room is cut back from it by a wire and a space.
Geom::LayerRects Net::wideMetalMargin(const Router::Router& router, const std::vector<const Geom::LayerRects*>& obs) const
{
  Geom::LayerRects margin;
  Geom::LayerRects own;
  std::set<int> layers;
  for (const auto* o : obs) for (const auto& l : *o) layers.insert(l.first);
  for (const int z : layers) {
    const auto& rules = router.wideSpaces(z);
    if (rules.empty()) continue;
    const auto is = _ndrspaces.find(z);
    const int space = std::max(std::min(router.spacex(z), router.spacey(z)), is != _ndrspaces.end() ? is->second : 0);
    PolySet metal;
    for (const auto* o : obs) {
      const auto it = o->find(z);
      if (it != o->end()) for (const auto& r : it->second) metal.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    }
    PolySet room;
    for (const auto& ws : rules) {
      if (ws.second <= space) continue;
      const int half = ws.first / 2, grow = ws.second - space;
      PolySet wide(metal);
      wide.shrink(half, half, half, half);
      if (wide.empty()) continue;
      wide.bloat(half + grow, half + grow, half + grow, half + grow);
      room += wide;
    }
    if (room.empty()) continue;
    if (own.empty()) own = ownMetalShapes();
    const auto io = own.find(z);
    if (io != own.end()) {
      const int clear = space + std::max(router.widthx(z), router.widthy(z));
      PRects parts;
      get_rectangles(parts, room);
      PolySet pins;
      for (const auto& r : io->second) {
        const Geom::Rect reach = r.bloatby(space);
        const bool tooClose = std::any_of(parts.begin(), parts.end(), [&reach](const PRect& k) {
          return bp::xl(k) < reach.xmax() && bp::xh(k) > reach.xmin() && bp::yl(k) < reach.ymax() && bp::yh(k) > reach.ymin(); });
        if (tooClose) pins.insert(PRect(r.xmin() - clear, r.ymin() - clear, r.xmax() + clear, r.ymax() + clear));
      }
      room -= pins;
    }
    PRects rects;
    get_rectangles(rects, room);
    if (rects.empty()) continue;
    auto& out = margin[z];
    for (const auto& k : rects) out.emplace_back(bp::xl(k), bp::yl(k), bp::xh(k), bp::yh(k));
    COUT_AT(LogLevel::NET) << "wide metal : " << out.size() << " rect(s) of extra room on layer " << z << " for net " << _name << '\n';
  }
  return margin;
}

// For each port of _pinSnapshot, then each of _wires, the group it is in: pins and wires that touch on a layer.
std::vector<size_t> Net::connected() const
{
  const size_t np = _pinSnapshot.size(), n = np + _wires.size();
  std::vector<size_t> up(n);
  std::iota(up.begin(), up.end(), size_t(0));
  std::function<size_t(size_t)> root = [&](size_t i) { while (up[i] != i) i = up[i] = up[up[i]]; return i; };
  auto shapes = [&](const size_t i) -> const Geom::LayerRects& {
    return i < np ? _pinSnapshot[i].second : _wires[i - np].shapes;
  };
  auto touch = [](const Geom::LayerRects& a, const Geom::LayerRects& b) {
    for (const auto& l : a) {
      const auto it = b.find(l.first);
      if (it == b.end()) continue;
      for (const auto& ra : l.second)
        for (const auto& rb : it->second)
        {                                                     // along an edge at least: a corner joins nothing
          const int dx = std::min(ra.xmax(), rb.xmax()) - std::max(ra.xmin(), rb.xmin());
          const int dy = std::min(ra.ymax(), rb.ymax()) - std::max(ra.ymin(), rb.ymin());
          if (dx >= 0 && dy >= 0 && dx + dy > 0) return true;
        }
    }
    return false;
  };
  for (size_t i = 0; i < n; ++i)
    for (size_t j = std::max(i + 1, np); j < n; ++j)          // two pins are joined by a wire only
      if (root(i) != root(j) && touch(shapes(i), shapes(j))) up[root(j)] = root(i);
  for (size_t i = 0; i < n; ++i) up[i] = root(i);
  return up;
}

size_t Net::clearWires(const std::function<bool(const Geom::LayerRects&)>& hit)
{
  std::vector<Wire> keep;
  if (_wiresWhole)
    for (auto& w : _wires) if (!hit(w.shapes)) keep.push_back(std::move(w));
  clearRoutes();
  _wires.swap(keep);
  const size_t np = _pinSnapshot.size();
  std::map<const Port*, size_t> at;
  for (size_t i = 0; i < np; ++i) at[_pinSnapshot[i].first] = i;
  for (bool changed = true; changed && !_wires.empty(); ) {
    const auto group = connected();
    std::vector<Wire> left;
    for (size_t w = 0; w < _wires.size(); ++w) {
      const auto a = at.find(_wires[w].a), b = at.find(_wires[w].b);
      if (a != at.end() && b != at.end() && group[a->second] == group[np + w] && group[b->second] == group[np + w])
        left.push_back(std::move(_wires[w]));
    }
    changed = left.size() < _wires.size();
    _wires.swap(left);
  }
  for (const auto& w : _wires) {
    Geom::MergeLayerRects(_routeshapes, w.shapes, &_bbox);
    Geom::MergeLayerRects(_routeshapeswithpins, w.shapes, &_bbox);
    for (const Port* p : {w.a, w.b})
      Geom::MergeLayerRects(const_cast<Geom::LayerRects&>(p->shapes()), w.shapes, &_bbox);
    _wirelen += w.len;
  }
  return _wires.size();
}

void Net::route(Router::Router& router, const Geom::LayerRects& l1, const Geom::LayerRects& l2, const Geom::LayerRects& l3, const bool update, const int uu, const Geom::Rect& bbox, const std::string& modname)
{
  //TIME_M();
#if DEBUG
  // SaveRestoreStream swaps the *global* std::cout/std::cerr rdbuf, which is
  // not safe for concurrent -threads routing (each worker thread would race
  // on the same global streambuf pointer); serialize this DEBUG-only per-net
  // log redirection rather than plumb thread-awareness into Net::route().
  static std::mutex debugLogMutex;
  std::lock_guard<std::mutex> debugLogGuard(debugLogMutex);
  SaveRestoreStream src(_name + "_route.log");
#endif
  _unroute = 0;
  _wirelen = 0;
  _openwires.clear();
  std::vector<const Pin*> sortedpins(_pins.begin(), _pins.end());
  std::sort(sortedpins.begin(), sortedpins.end(),
      [](const Pin* a, const Pin* b) { return a->name() < b->name(); });
  for (auto& pin : sortedpins) {
    for (auto& p : pin->ports()) {
      Geom::MergeLayerRects(_routeshapeswithpins, p->shapes(), &_bbox);
    }
  }
  if (router.debug()) {
    const Geom::LayerRects *obs[] = {&l1, &l2, &l3};
    writeLEF(modname, uu, bbox, obs);
  }
  if (_hopeless) {
    _unroute = 1;
    return;
  }
  if (_exclude) {
    COUT_AT(LogLevel::NET) << "excluding net : " << _name << " from routing\n";
    return;
  }
  COUT_AT(LogLevel::NET) << "net : " << _name << " num pins : " << _pins.size() << '\n';
  bool corridorGuided = false;
  router.setFineGrid(_paired);
  router.setTrialSearch(_quick);
  if (_pins.size() > 1) {
    COUT_AT(LogLevel::NET) << "routing net : " << _name << ' ' << halfpm() << '\n';
    /*for (int i : {0, 1}) {
      for (auto& l : (i ? l1 : l2)) {
        for (auto& o : l.second) {
          COUT << "obs : " << l.first << ' ' << o.str() << '\n';
        }
      }
    }*/
    const bool tracing = router.traceSameNetObstacles();
    const Geom::LayerRects l3t = tracing ? dropSameNetObstacles(l3) : Geom::LayerRects();
    const Geom::LayerRects obt = tracing ? dropSameNetObstacles(_obstacles) : Geom::LayerRects();
    const Geom::LayerRects wideRoom = wideMetalMargin(router, {&l1, &l2, tracing ? &l3t : &l3, tracing ? &obt : &_obstacles});

    PortPairs ppairs = (_driver.empty() ? reorderPorts() : clockRouteOrder());

    // corridor walls at a pitch margin; corridorOut/edgesOut only for the base call
    auto buildKeepout = [&](const int pitchMul, Geom::Rects* corridorOut, Geom::Rects* edgesOut) -> Geom::LayerRects {
      Geom::LayerRects ko;
      int pitch = 0;
      for (int z = router.minLayer(); z <= router.maxLayer(); ++z) {
        pitch = std::max(pitch, std::max(router.baseWidthX(z), router.baseWidthY(z))
                              + std::max(router.baseSpaceX(z), router.baseSpaceY(z)));
      }
      auto corridor = rsmtCorridor(pitch * pitchMul);
      if (!corridor.empty() && bbox.valid()) {
        PolySet cs;
        for (const auto& r : corridor) cs.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
        PolySet box;
        box.insert(PRect(bbox.xmin(), bbox.ymin(), bbox.xmax(), bbox.ymax()));
        cs &= box;
        PRects crects;
        get_rectangles(crects, cs);
        corridor.clear();
        for (const auto& c : crects) corridor.emplace_back(bp::xl(c), bp::yl(c), bp::xh(c), bp::yh(c));
      }
      int nholes = 0;
      const auto edges = outlineBoxes(corridor, RSMT_EDGE_WIDTH, &nholes, router.mfgGrid());
      if (!edges.empty()) {
        for (const auto& r : edges) {
          for (int z = router.minLayer(); z <= router.maxLayer(); ++z) ko[z].push_back(r);
        }
        COUT_AT(LogLevel::NET) << "RSMT corridor for net " << _name << " (" << pitchMul << " pitch margin) : "
             << corridor.size() << " band(s), " << nholes << " hole(s), boundary " << edges.size()
             << " wall(s) on layers " << router.minLayer() << ".." << router.maxLayer() << '\n';
      }
      if (corridorOut) *corridorOut = corridor;
      if (edgesOut) *edgesOut = edges;
      return ko;
    };
    // seed grid lines in the corridor bands; re-run after clearObstacles(true)
    auto seedCorridorGrid = [&](const Geom::Rects& bands) {
      router.setCorridorBands(bands);
      if (bands.empty() || !router.seedCorridor()) return;
      int pitch = 0;
      for (int z = router.minLayer(); z <= router.maxLayer(); ++z) {
        pitch = std::max(pitch, std::max(router.baseWidthX(z), router.baseWidthY(z))
                              + std::max(router.baseSpaceX(z), router.baseSpaceY(z)));
      }
      if (pitch <= 0) return;
      const int step = pitch * 4;
      const int minLen = pitch * 4;
      const int maxSeedsPerBand = 3;   // a few stops per band is enough; each is a grid line
      auto seedSpan = [&](const int lo, const int hi, auto addSeed) {
        const int len = hi - lo;
        if (len < minLen) return;
        const int n = std::min(maxSeedsPerBand, len / step);
        if (n <= 0) return;
        for (int i = 1; i <= n; ++i) {
          addSeed(lo + static_cast<int>(static_cast<long long>(len) * i / (n + 1)));
        }
      };
      for (const auto& r : bands) {
        seedSpan(r.xmin(), r.xmax(), [&](int x) { router.addSeedX(x); });
        seedSpan(r.ymin(), r.ymax(), [&](int y) { router.addSeedY(y); });
        // and the centreline (the drawn line itself, for a drawn corridor)
        router.addSeedX((r.xmin() + r.xmax()) / 2);
        router.addSeedY((r.ymin() + r.ymax()) / 2);
      }
    };
    // dropSameNetObstacles runs per pair: this net grows as pairs route

    Geom::LayerRects keepoutWalls;
    // a drawn corridor applies with or without -rsmt
    const int corridorPitchBase = (_corridorPitch > 0) ? _corridorPitch : RSMT_CORRIDOR_PITCHES;
    // a rip-up's routes (setQuick) are always held to a corridor: they are tried many times over and most fail, and
    // nothing else bounds a search through wires that are priced and not forbidden
    if (router.rsmtCorridor() || !_corridorTopology.empty() || _quick) {
      keepoutWalls = buildKeepout(corridorPitchBase, &_corridor, &_corridorEdges);
    }
    // NDR "corridor_guide_weight": install the drawn polyline as the router's
    // guide (per unit length). Symmetry's guide, if any, takes precedence.
    if (_corridorGuideWeight > 0 && _corridorTopology.size() >= 2) {
      if (router.hasGuide()) {
        COUT_AT(LogLevel::NET) << "corridor guide for net " << _name << " skipped : a symmetry guide is already installed\n";
      } else {
        Geom::LayerRects g;
        for (size_t i = 0; i + 1 < _corridorTopology.size(); ++i) {
          const auto& a = _corridorTopology[i];
          const auto& b = _corridorTopology[i + 1];
          const Geom::Rect seg(std::min(a.first, b.first), std::min(a.second, b.second),
                               std::max(a.first, b.first), std::max(a.second, b.second));
          for (int z = router.minLayer(); z <= router.maxLayer(); ++z) g[z].push_back(seg);
        }
        int pitch = 0;
        for (int z = router.minLayer(); z <= router.maxLayer(); ++z) {
          pitch = std::max(pitch, std::max(router.baseWidthX(z), router.baseWidthY(z))
                                + std::max(router.baseSpaceX(z), router.baseSpaceY(z)));
        }
        router.setGuide(g, _corridorGuideWeight * router.baseUnitCost(), std::max(pitch, 1));
        corridorGuided = true;
        COUT_AT(LogLevel::NET) << "corridor guide for net " << _name << " : weight " << _corridorGuideWeight
             << " x " << router.baseUnitCost() << " per unit length per pitch (" << pitch
             << ") of deviation from the drawn line\n";
      }
    }

    // NDR cap_critical / avoid: an extra cost per unit length, the same for every connection of this net
    std::vector<Router::CostType> capExtra;
    std::vector<Geom::Rects> zoneFull, zoneHalf;
    Router::CostType zoneWeight = 0;
    std::set<int> zoneSeedX, zoneSeedY;
    {
      const int nz = router.maxLayer() + 1, lo = router.minLayer(), top = router.topMetalLayer();
      const Router::CostType m1rate = router.baseRate(lo);
      if (capWeight() > 0) {
        const double cref = router.unitC(lo);
        if (cref > 0) {
          capExtra.assign(nz, 0);
          for (int z = lo; z < nz; ++z) capExtra[z] = capWeight() * m1rate * router.unitC(z) / cref;
          if (verboseAt(LogLevel::NET)) {
            COUT << "CAPCOST net " << _name << " : weight " << capWeight() << " x " << m1rate << " per unit length x C_z/C_"
                 << lo << " :";
            for (int z = lo; z < nz; ++z) COUT << ' ' << z << ':' << capExtra[z];
            COUT << '\n';
          }
        } else {
          COUT_AT(LogLevel::NET) << "CAPCOST net " << _name << " : layer " << lo << " has no UnitC; the capacitance term is off\n";
        }
      }
      if (avoidWeight() > 0 && !aggressors().empty()) {
        zoneFull.assign(nz, Geom::Rects()); zoneHalf.assign(nz, Geom::Rects());
        zoneWeight = avoidWeight() * m1rate;
        auto grown = [](const Geom::Rect& r, const int d) {
          return Geom::Rect(r.xmin() - d, r.ymin() - d, r.xmax() + d, r.ymax() + d);
        };
        auto half = [&](const int z) { return std::max(router.baseWidthX(z), router.baseWidthY(z)) / 2; };
        size_t nfull = 0, nhalf = 0;
        std::string names;
        for (const Net* a : aggressors()) {
          names += (names.empty() ? "" : ",") + a->name();
          for (const auto& l : a->routeShapesWithPins()) {
            const int z = l.first;
            if (z > top) continue;                      // via layers and anything above the metals
            for (const auto& r : l.second) {
              if (z >= lo && z < nz) {
                const int d = (avoidDist() > 0 ? avoidDist() : 2 * std::max(router.baseSpaceX(z), router.baseSpaceY(z)));
                zoneFull[z].push_back(grown(r, d + half(z))); ++nfull;
              }
              for (const int zz : {z - 1, z + 1}) {
                if (zz < lo || zz >= nz) continue;
                zoneHalf[zz].push_back(grown(r, half(zz))); ++nhalf;
              }
            }
          }
        }
        for (const auto* zs : {&zoneFull, &zoneHalf})
          for (const auto& rs : *zs)
            for (const auto& r : rs) {
              zoneSeedX.insert(r.xmin()); zoneSeedX.insert(r.xmax());
              zoneSeedY.insert(r.ymin()); zoneSeedY.insert(r.ymax());
            }
        COUT_AT(LogLevel::NET) << "COUPLING net " << _name << " : avoid " << names << " : " << nfull << " zone(s) at weight "
             << zoneWeight << ", " << nhalf << " at half weight on adjacent layers, " << zoneSeedX.size() << " x "
             << zoneSeedY.size() << " grid line(s) added\n";
      }
    }
    // installed after each clearObstacles(true), which also drops the seeds
    auto installNetExtra = [&]() {
      if (_gridX) for (const int x : *_gridX) router.addZoneLineX(x);
      if (_gridY) for (const int y : *_gridY) router.addZoneLineY(y);
      if (capExtra.empty() && zoneWeight <= 0) return;
      router.setNetExtraCost(capExtra, zoneFull, zoneHalf, zoneWeight);
      for (const int x : zoneSeedX) router.addZoneLineX(x);
      for (const int y : zoneSeedY) router.addZoneLineY(y);
    };

    for (auto& pp : ppairs) {
      const auto& port1 = pp.first;
      const auto& port2 = pp.second;
      if (_openOnly && _wiresWhole && !_wires.empty()) {
        // the grid of a connection that is there already costs as much to lay out as any other's
        const auto group = connected();
        size_t g1 = group.size(), g2 = group.size();
        for (size_t i = 0; i < _pinSnapshot.size(); ++i) {
          if (_pinSnapshot[i].first == port1) g1 = group[i];
          if (_pinSnapshot[i].first == port2) g2 = group[i];
        }
        if (g1 < group.size() && g1 == g2) continue;
      }
      router.clearSourceTargets();
      if (verboseAt(LogLevel::NET)) COUT << "routing ports : " << port1->name() << ' ' << port2->name() << '\n';
      router.setName(_name + "__" + port1->name() + "__" + port2->name());
      router.setMBox(bbox);
      const auto& p1 = port1->shapes();
      const auto& p2 = port2->shapes();
      bool preflayersrctgt{true};
      Geom::LayerRects samenetobst;
      auto addSrcTgtShapes = [&]() {
      samenetobst.clear();
      router.clearSameNetCuts();
      Geom::LayerRects samenet;
      for (auto* pin : _pins) {
        for (auto* port : pin->ports()) {
          for (auto& l : port->shapes()) {
            samenet[l.first].insert(samenet[l.first].end(), l.second.begin(), l.second.end());
          }
        }
      }
      router.setSameNetShapes(samenet);
      for (auto src : {true, false}) {
        bool preflayer{false};
        for (auto& l : _preflayers) {
          const auto& p = (src ? p1 : p2);
          auto it = p.find(l);
          if (it != p.end() && !it->second.empty()) {
            preflayer = true;
            break;
          }
        }
        preflayersrctgt &= preflayer;
        if (!_preflayers.empty()) {
          COUT_AT(LogLevel::NET) << "pref layer pin" << (preflayer ? "" : " not") << " found for " << (src ? port1->name() : port2->name()) << '\n';
        }
        for (auto& l : (src ? p1 : p2)) {
          if (l.first > router.maxLayer() || l.first < router.minLayer()) {
            // our own cuts: a new via may stack exactly on one, so they are
            // checked separately (Router::cutClearOfSameNet), not as obstacles
            const bool cut = router.isViaLayerIndex(l.first);
            for (auto& s : l.second) {
              if (cut) router.addSameNetCut(l.first, s);
              else samenetobst[l.first].push_back(s);
            }
            continue;
          }
          if (preflayer && _preflayers.find(l.first) == _preflayers.end()) continue;
          //COUT << "port : " << (src ? port1->name() : port2->name()) << " layer " << l.first << '\n';
          for (auto& s : l.second) {
            if (src) {
              router.addSourceShapes(s, l.first);
            } else {
              router.addTargetShapes(s, l.first);
            }
          }
        }
      }
      };
      addSrcTgtShapes();
      router.updatendr(update, _ndrwidths, _ndrspaces, _ndrdirs, _preflayers, _ndrvias);
#if DEBUG
      COUT << "adding line of sight nodes if they exist\n";
#endif
      int losbands{0};
      for (auto& l : p1) {
        auto it = p2.find(l.first);
        if (preflayersrctgt && !_preflayers.empty() &&
            _preflayers.find(l.first) == _preflayers.end()) continue;
        if (it == p2.end()) continue;
        for (auto& s1 : l.second) {
          for (auto& s2 : it->second) {
            if (s1.xmin() < s2.xmax() && s1.xmax() > s2.xmin()) {
              const int xmin(std::max(s1.xmin(), s2.xmin()));
              const int xmax(std::min(s1.xmax(), s2.xmax()));
              if (xmax - xmin >= router.widthy(l.first)) {
                router.addSourceTarget(Geom::Rect(xmin, s1.ymin(), xmax, s1.ymax()), l.first, true);
                router.addSourceTarget(Geom::Rect(xmin, s2.ymin(), xmax, s2.ymax()), l.first, false);
                ++losbands;
              }
            } else if (s1.ymin() < s2.ymax() && s1.ymax() > s2.ymin()) {
              const int ymin(std::max(s1.ymin(), s2.ymin()));
              const int ymax(std::min(s1.ymax(), s2.ymax()));
              if (ymax - ymin >= router.widthx(l.first)) {
                router.addSourceTarget(Geom::Rect(s1.xmin(), ymin, s1.xmax(), ymax), l.first, true);
                router.addSourceTarget(Geom::Rect(s2.xmin(), ymin, s2.xmax(), ymax), l.first, false);
                ++losbands;
              }
            }
          }
        }
      }
      if (losbands) {
        COUT_AT(LogLevel::NET) << "line of sight bands added : " << losbands << " for " << router.name() << '\n';
      }
      if (_detour) router.allowDetour();
      router.addObstacles(l1, true);
      router.addObstacles(l2, true);
      router.addObstacles(tracing ? l3t : l3, true);
      router.addObstacles(tracing ? obt : _obstacles, true);
      router.addObstacles(samenetobst, true);
      router.addObstacles(wideRoom, true);
      const Geom::LayerRects keepout = trimWallToOwnMetal(keepoutWalls);
      if (getenv("HANAN_DEBUG_ESCAPE")) {
        for (auto& l : keepoutWalls) {
          auto it2 = keepout.find(l.first);
          const size_t after = (it2 == keepout.end()) ? 0 : it2->second.size();
          CERR << "DEBUGESCAPE keepoutWalls layer " << l.first << " before=" << l.second.size()
               << " after-drop=" << after << '\n';
        }
      }
      router.addObstacles(keepout, true, true);
      seedCorridorGrid(_corridor);
      installNetExtra();
      auto sol = router.findSol();
      if (!router.lastSolutionFound() && !keepout.empty()) {
        // widen the corridor a few times before dropping it
        auto retryAttempt = [&](const Geom::LayerRects& ko, const std::string& stage,
                                const Geom::Rects& bands) -> Geom::LayerRects {
          router.clearObstacles(true);
          router.clearSourceTargets();
          // distinct debug-dump name per retry stage
          router.setName(_name + "__" + port1->name() + "__" + port2->name() + "__" + stage);
          router.setMBox(bbox);
          addSrcTgtShapes();
          router.updatendr(update, _ndrwidths, _ndrspaces, _ndrdirs, _preflayers, _ndrvias);
          if (_detour) router.allowDetour();
          router.addObstacles(l1, true);
          router.addObstacles(l2, true);
          router.addObstacles(tracing ? l3t : l3, true);
          router.addObstacles(tracing ? obt : _obstacles, true);
          router.addObstacles(samenetobst, true);
          router.addObstacles(wideRoom, true);
          if (!ko.empty()) router.addObstacles(ko, true, true);
          seedCorridorGrid(bands);
          installNetExtra();
          return router.findSol();
        };
        // per net: corridor_pitch may override the base
        // a rip-up's route gets one wider corridor and is never let loose
        const std::vector<int> RETRY_PITCH_MULS = _quick
            ? std::vector<int>{corridorPitchBase * 4}
            : std::vector<int>{corridorPitchBase * 2, corridorPitchBase * 4, corridorPitchBase * 8};
        bool widened = false;
        for (const int mul : RETRY_PITCH_MULS) {
          Geom::Rects widerBands;
          const Geom::LayerRects wider = trimWallToOwnMetal(buildKeepout(mul, &widerBands, nullptr));
          COUT_AT(LogLevel::NET) << "RSMT corridor blocked " << port1->name() << " -> " << port2->name()
               << " ; retrying with a wider corridor (" << mul << " pitch margin)\n";
          sol = retryAttempt(wider, "margin" + std::to_string(mul), widerBands);
          if (router.lastSolutionFound()) { widened = true; break; }
        }
        if (!widened && !_quick) {
          COUT_AT(LogLevel::NET) << "RSMT corridor still blocks " << port1->name() << " -> " << port2->name()
               << " at " << RETRY_PITCH_MULS.back() << " pitch margin; routing this pair unconstrained\n";
          sol = retryAttempt(Geom::LayerRects(), "unconstrained", Geom::Rects());
        }
      }
      // Not sol.empty(): a source and target that already coincide need zero
      // additional shapes and legitimately return an empty sol on success.
      if (router.lastSolutionFound()) {
        _wirelen += router.solLength();
#if DEBUG
        for (auto& l : sol) {
          for (auto& s : l.second) {
            COUT << "sol : " << l.first << ' ' << s.str() << ' ' << s.width() << ' ' << s.height() << '\n';
          }
        }
#endif
        if (port1->isVirtualPort() || port2->isVirtualPort()) {
          for (auto i : {true, false}) {
            auto& port = i ? port1 : port2;
            if (port->isVirtualPort()) {
              auto& shapes = port->shapes();
              bool merged{false};
              for (auto& l : sol) {
                auto it = shapes.find(l.first);
                if (it != shapes.end()) {
                  for (auto& r : l.second) {
                    for (auto& rp : it->second) {
                      if (rp.overlaps(r)) {
                        if ((rp.ymin() == r.ymin() && rp.ymax() == r.ymax())
                            || (rp.xmin() == r.xmin() && rp.xmax() == r.xmax())) {
                          r.merge(rp);
                          merged = true;
                          break;
                        }
                      }
                    }
                  }
                  if (merged) break;
                }
                if (merged) break;
              }
            }
          }
        }
        Geom::MergeLayerRects(_routeshapeswithpins, sol, &_bbox);
        Geom::MergeLayerRects(_routeshapes, sol, &_bbox);
        if (port1->isVirtualPort() || port2->isVirtualPort()) _wiresWhole = false;
        else if (!sol.empty()) _wires.push_back(Wire{port1, port2, sol, static_cast<long>(router.solLength())});
      } else {
        _unroute = 1;
        addOpenWire(router.name());
      }
      if (!port1->isVirtualPort() || !_driver.empty()) {
        if (verboseAt(LogLevel::NET)) COUT << "Adding routes to " << port1->name() << ' ' << sol.size() << std::endl;
        Geom::MergeLayerRects(const_cast<Geom::LayerRects&>(port1->shapes()), sol, &_bbox);
        if (port2->isVirtualPort()) {
          Geom::MergeLayerRects(const_cast<Geom::LayerRects&>(port1->shapes()), port2->shapes(), &_bbox);
          Geom::MergeLayerRects(_routeshapeswithpins, port2->shapes(), &_bbox);
          Geom::MergeLayerRects(_routeshapes, port2->shapes(), &_bbox);
        }
      }
      if (!port2->isVirtualPort() || !_driver.empty()) {
        if (verboseAt(LogLevel::NET)) COUT << "Adding routes to " << port2->name() << ' ' << sol.size() << std::endl;
        Geom::MergeLayerRects(const_cast<Geom::LayerRects&>(port2->shapes()), sol, &_bbox);
        if (port1->isVirtualPort()) {
          Geom::MergeLayerRects(const_cast<Geom::LayerRects&>(port2->shapes()), port1->shapes(), &_bbox);
          Geom::MergeLayerRects(_routeshapeswithpins, port1->shapes(), &_bbox);
          Geom::MergeLayerRects(_routeshapes, port1->shapes(), &_bbox);
        }
      }
      router.clearObstacles(true);
      router.clearNetExtraCost();
    }
  }
  if (corridorGuided) router.clearGuide();
  // a corridor the rip-up alone asked for bounded the search and is not the net's to show (the DEF draws them)
  if (_quick && !router.rsmtCorridor() && _corridorTopology.empty()) {
    _corridor.clear();
    _corridorEdges.clear();
  }
  // Final-pass diagnostics: if this net was left open, dump a debug LEF holding
  // its pins (the sources/targets) and the three obstacle sets the A* search
  // faced (routed nets, unrouted-net pins, module obstacles) so the blockage can
  // be inspected. Single-pin (non-routable) and excluded nets never reach here
  // as open, so only genuine failures are written.
  if (router.dumpOpenNets() && _unroute) {
    const Geom::LayerRects* obs[] = {&l1, &l2, &l3};
    writeLEF(modname, uu, bbox, obs);
    COUT << "wrote open-net debug LEF : net_" << modname << '_' << _name << ".lef\n";
  }
}

void Net::writeLEF(const std::string& modname, const int uu, const Geom::Rect& bbox, const Geom::LayerRects* obs[]) const
{
  auto name(("net_" + modname + "_" + _name + ".lef"));
  COUT_AT(LogLevel::NET) << "writing LEF file : " << name << "\n";
  std::ofstream ofs(name);
  if (ofs.is_open()) {
    ofs << "MACRO " << modname << "\n";
    ofs << "  UNITS\n    DISTANCE MICRONS " << uu << ";\n  END UNITS\n";
    ofs << "  ORIGIN "  << bbox.xmin()  << ' ' << bbox.ymin() << " ;\n";
    ofs << "  FOREIGN " << name << ' '  << (1.*bbox.xmin()/uu) << ' ' << (1.*bbox.ymin()/uu) << " ;\n";
    ofs << "  SIZE "    << (1.*bbox.width()/uu) << " BY " << (1.* bbox.height()/uu) << " ;\n";
    for (auto& v : {0, 1}) {
      for (auto& p : (v ? _pins : _vpins)) {
        ofs << "  PIN " << p->name() <<"\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n";
        for (auto& pp : p->ports()) {
          ofs << "    PORT\n";
          for (auto& l : pp->shapes()) {
            ofs << "      LAYER " << layerName(l.first) << "_PIN ;\n";
            for (auto& r : l.second) {
              ofs << "        RECT " << (1.*r.xmin()/uu) << ' ' << (1.*r.ymin()/uu) << ' ' << (1.*r.xmax()/uu) << ' ' << (1.*r.ymax()/uu) << " ;\n";
            }
          }
          ofs << "      END\n";
        }
        ofs <<"  END " << p->name() << '\n';
      }
    }
    ofs << "  OBS\n";
    for (unsigned i = 0; i < 4; ++i) {
      if (i == 3 || obs[i]) {
        for (auto& l : (i < 3 ? *obs[i] : _obstacles)) {
          ofs << "      LAYER " << layerName(l.first) << " ;\n";
          for (auto r : l.second) {
            //if (r.AND(_bbox)) {
              ofs << "        RECT " << (1.*r.xmin()/uu) << ' ' << (1.*r.ymin()/uu) << ' ' << (1.*r.xmax()/uu) << ' ' << (1.*r.ymax()/uu) << " ;\n";
            //}
          }
        }
      }
    }
    ofs << "    LAYER BBOX ;\n";
    ofs << "      RECT " << (1.*_bbox.xmin()/uu) << ' ' << (1.*_bbox.ymin()/uu) << ' ' << (1.*_bbox.xmax()/uu) << ' ' << (1.*_bbox.ymax()/uu) << " ;\n";
    ofs << "  END\n";
    ofs << "END " << modname << "\nEND LIBRARY\n";
  }
}

}
