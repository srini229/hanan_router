#include "Util.h"
#include "Placement.h"
#include "Escape.h"
#include "Router.h"
#include <unordered_map>
#include <unordered_set>
#include <tuple>
#include <exception>
#include <functional>

#include <algorithm>
#include <random>
#include <thread>
#include <mutex>
#include <queue>
#include <sstream>
#include <iostream>
#include <pthread.h>

namespace Placement {

std::chrono::nanoseconds Module::writeTime{0}, Module::checkTime{0};

void Port::print() const
{
  COUT << "port : " << _name << '\n';
  for (const auto& l : _shapes) {
    COUT << "\tlayer : " << l.first << '\n';
    for (const auto& r : l.second) {
      COUT << "\t\t" << r.str() << '\n';
    }
  }
}

void Port::addRect(const int layer, const Geom::Rect& r)
{
  auto it = _shapes.find(layer);
  if (it != _shapes.end()) {
    bool pushed{false};
    for (auto& s : it->second) {
      if (r.contains(s)) {
        pushed = true;
        s = r;
        break;
      }
      if (s.contains(r)) {
        pushed = true;
        break;
      }
      if (r.overlaps(s)) {
        if (r.xmin() == s.xmin() && r.xmax() == s.xmax()) {
          s.ymin() = std::min(s.ymin(), r.ymin());
          s.ymax() = std::max(s.ymax(), r.ymax());
          pushed = true;
        } else if (r.ymin() == s.ymin() && r.ymax() == s.ymax()) {
          s.xmin() = std::min(s.xmin(), r.xmin());
          s.xmax() = std::max(s.xmax(), r.xmax());
          pushed = true;
        }
      }
    }
    if (!pushed) it->second.push_back(r);
  } else {
    _shapes[layer].push_back(r);
  }
  _bbox.merge(r);
}

Port* Port::getTransformedPort(const Geom::Transform& tr) const
{
  Port* port = new Port(_name);
  for (const auto& ls : _shapes) {
    for (const auto& s : ls.second) {
      port->_shapes[ls.first].push_back(tr.transform(s));
    }
  }
  port->_bbox = tr.transform(_bbox);
  return port;
}

void Pin::print() const
{
  COUT << "pin : " << _name << '\n';
  for (auto& p : _ports) p->print();
}

Module::~Module()
{
  for (auto& p : _pins) delete p.second;
  for (auto& i : _instances) delete i;
  _pins.clear();
  _instances.clear();
}

void Module::build()
{
  for (auto& i : _instances) i->build();
  for (auto& t : _tmpnetpins) {
    for (auto& instpin : t.second) {
      auto it = instpin.first->_pins.find(instpin.second);
      if (it != instpin.first->_pins.end()) {
        const_cast<Net*>(t.first)->addPin(it->second);
      }
    }
  }
  _tmpnetpins.clear();
}

int Module::mergeCoincidentNets()
{
  // Index every real-pin footprint as (layer, rect). When a footprint is already
  // owned by a different net, the two nets occupy the same physical point and are
  // electrically one -- union them (union-find over Net*).
  std::map<std::tuple<int, int, int, int, int>, Net*> owner;
  std::map<Net*, Net*> uf;
  for (auto& np : _nets) uf[&np.second] = &np.second;
  auto find = [&](Net* n) -> Net* {
    Net* r = n;
    while (uf[r] != r) r = uf[r];
    while (uf[n] != r) { Net* nx = uf[n]; uf[n] = r; n = nx; }  // path-halve
    return r;
  };
  for (auto& np : _nets) {
    Net* net = &np.second;
    for (auto pin : net->pins())
      for (auto port : pin->ports())
        for (auto& l : port->shapes())
          for (auto& r : l.second) {
            auto key = std::make_tuple(l.first, r.xmin(), r.ymin(), r.xmax(), r.ymax());
            auto it = owner.find(key);
            if (it == owner.end()) { owner.emplace(key, net); continue; }
            Net* a = find(it->second), *b = find(net);
            if (a != b) uf[b] = a;
          }
  }
  // Move every merged net's pins into its representative and empty the originals
  // so they route as a single connected net (and cannot short each other). Skip
  // pins whose footprint the representative already covers -- two pins on the
  // exact same point would otherwise become a degenerate (zero-length) routing
  // pair that the maze router cannot solve.
  using FP = std::tuple<int, int, int, int, int>;
  auto pinFootprints = [](const Pin* p, std::set<FP>& s) {
    for (auto port : p->ports())
      for (auto& l : port->shapes())
        for (auto& r : l.second)
          s.emplace(l.first, r.xmin(), r.ymin(), r.xmax(), r.ymax());
  };
  int merges = 0;
  for (auto& np : _nets) {
    Net* net = &np.second;
    Net* rep = find(net);
    if (rep == net) continue;
    std::set<FP> have;
    for (auto pin : rep->pins()) pinFootprints(pin, have);
    COUT << "WARNING: net " << net->name() << " has pin(s) coincident with net "
         << rep->name() << "; merging them into one connected net\n";
    for (auto pin : net->pins()) {
      std::set<FP> fp;
      pinFootprints(pin, fp);
      bool dup = false;
      for (const auto& f : fp) if (have.count(f)) { dup = true; break; }
      if (!dup) { rep->addPin(pin); have.insert(fp.begin(), fp.end()); }
    }
    net->clearPins();
    ++merges;
  }
  if (merges)
    COUT_AT(LogLevel::NET) << "merged " << merges << " coincident-pin net(s) in module " << _name << '\n';
  return merges;
}

void Module::route(Router::Router& router, const std::string& outdir)
{
  TIME_M();
  if (!_routed) {
    snapshotPreRoute();
    router.setuu(_uu);
    //writeDEF("_before");
    router.clearObstacles();
    router.clearObstacles(true);
    size_t dupobs = 0;
    for (auto& inst : _instances) {
      auto m = inst->module();
      if (!m) {
        CERR << "ERROR: instance '" << inst->name() << "' in module '"
             << _name << "' has no resolved template; skipping\n";
        continue;
      }
      if (!m->routed()) {
        const_cast<Module*>(m)->route(router, outdir);
      }
      inst->build(true);
      // An obstacle rect lying inside one of the macro's own pin polygons is
      // that pin redrawn as blockage. It protects nothing -- a pin is already an
      // obstacle to every other net in its own right -- and it walls that pin's
      // own escapes in. The pin area is built lazily, only for a layer whose
      // bounding box actually swallows an obstacle rect.
      struct PinArea { Geom::Rect bbox; Geom::Rects rects; PolySet area; bool built{false}; };
      std::map<int, std::vector<PinArea>> selfpins;
      if (!m->obstacles().empty()) {
        for (auto& pp : inst->_pins) {
          std::map<int, PinArea> per;
          for (auto& port : pp.second->ports())
            for (auto& l : port->shapes())
              for (const auto& r : l.second) {
                auto& a = per[l.first];
                a.bbox.merge(r);
                a.rects.push_back(r);
              }
          for (auto& e : per) selfpins[e.first].push_back(std::move(e.second));
        }
      }
      auto coveredByPin = [&selfpins](const int l, const Geom::Rect& r) {
        auto it = selfpins.find(l);
        if (it == selfpins.end()) return false;
        for (auto& a : it->second) {
          if (!a.bbox.contains(r)) continue;
          if (!a.built) {
            for (const auto& p : a.rects) a.area.insert(PRect(p.xmin(), p.ymin(), p.xmax(), p.ymax()));
            a.built = true;
          }
          using namespace boost::polygon::operators;
          PolySet left;
          left.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
          left -= a.area;
          PRects out;
          get_rectangles(out, left);
          if (out.empty()) return true;
        }
        return false;
      };
      for (const auto& l : m->obstacles()) {
        for (const auto& r : l.second) {
          const Geom::Rect tr = inst->transform(r);
          if (coveredByPin(l.first, tr)) { ++dupobs; continue; }
          _obstacles[l.first].push_back(tr);
        }
      }
      for (const auto& l : m->internalroutes()) {
        for (const auto& r : l.second) {
          _obstacles[l.first].push_back(inst->transform(r));
          _internalroutes[l.first].push_back(inst->transform(r));
        }
      }
    }
    if (dupobs)
      COUT_AT(LogLevel::NET) << "dropped " << dupobs << " obstacle(s) covered by a pin shape in module "
           << _name << '\n';
    updateNets();
    mergeCoincidentNets();   // warn + merge nets whose pins sit on the same point
    {
      std::set<const Pin*> connectedPins;
      for (auto& n : _nets) {
        for (auto& p : n.second.pins()) connectedPins.insert(p);
      }
      for (auto& inst : _instances) {
        for (auto& pp : inst->_pins) {
          const Pin* pin = pp.second;
          if (connectedPins.count(pin)) continue;
          for (auto& port : pin->ports()) {
            for (auto& l : port->shapes()) {
              for (auto& r : l.second) {
                COUT_AT(LogLevel::NET) << "protecting unconnected pin " << pin->name() << " : adding obstacle layer "
                     << l.first << ' ' << r.str() << '\n';
                _obstacles[l.first].push_back(r);
              }
            }
          }
        }
      }
    }
    NetsVec nets;
    for (auto &n : _nets) {
      if (std::find(_routeorder.begin(), _routeorder.end(), &n.second) == _routeorder.end()) {
        nets.push_back(&n.second);
      }
    }
    // NDR "avoid": each victim's aggressor nets, by name, in this module
    bool anyAvoid = false;
    for (auto& n : _nets) {
      if (n.second.avoidNames().empty()) continue;
      std::vector<const Net*> ag;
      for (const auto& a : n.second.avoidNames()) {
        auto it = _nets.find(a);
        if (it != _nets.end() && &it->second != &n.second) ag.push_back(&it->second);
        else COUT << "COUPLING net " << n.first << " : aggressor " << a << " is not a net of module " << _name << '\n';
      }
      n.second.setAggressors(ag);
      anyAvoid |= !ag.empty();
    }
    std::sort(nets.begin(), nets.end(), [](const Net* a, const Net* b) -> bool
        { return a->halfpm() < b->halfpm(); });
    nets.insert(nets.begin(), _routeorder.begin(), _routeorder.end());
    COUT_AT(LogLevel::NET) << " routing : " << _name << "; num nets : " << nets.size() << "; use pin width : " << ((_usepinwidth == 1) ? 1 : 0) << '\n';
    //router.addObstacles(_obstacles);
    router.setModName(_name);
    COUT_AT(LogLevel::NET) << "setting module name : " << _name << '\n';
    router.setusepinwidth((_usepinwidth == 1) ? true : false);
    // wide pattern bound only for small modules
    static const size_t SMALL_HIERARCHY_NETS = 10;
    router.setWidePatternBound(nets.size() < SMALL_HIERARCHY_NETS);
    static std::set<std::string> debugnet(splitString((getenv("HANAN_DEBUG_NET") ? std::string(getenv("HANAN_DEBUG_NET")) : std::string("")), ','));
    static const int m1Layer = []() {
      for (int i = 0; i < static_cast<int>(LAYER_NAMES.size()); ++i) {
        if (LAYER_NAMES[i] == "M1") return i;
      }
      return -1;
    }();

    int parPad = 0;
    for (int z = router.minLayer(); z <= router.maxLayer(); ++z) {
      parPad = std::max(parPad,
          std::max(router.baseWidthX(z), router.baseWidthY(z))
        + std::max(router.baseSpaceX(z), router.baseSpaceY(z)));
    }
    parPad *= 2;

    // Pin bbox of each net, cached: pins never move, so it is computed once here
    // (ports are still pin-only) and reused by every batching / obstacle-filter
    // pass instead of being recomputed for each net on each reorder attempt.
    auto computePinBBox = [](const Net* n) -> Geom::Rect {
      Geom::Rect b;
      for (auto virt : {true, false}) {
        const auto& pins = virt ? n->virtualpins() : n->pins();
        for (auto& pin : pins)
          for (auto& p : pin->ports())
            for (auto& l : p->shapes())
              for (auto& r : l.second) b.merge(r);
      }
      return b;
    };
    std::unordered_map<const Net*, Geom::Rect> pinBoxCache;
    pinBoxCache.reserve(nets.size());
    for (auto n : nets) pinBoxCache.emplace(n, computePinBBox(n));
    auto pinBBox = [&](const Net* n) -> const Geom::Rect& { return pinBoxCache.at(n); };

    // ---- symmetric_nets : route the first of a pair, then mirror its solution as
    // a guide that biases the A* search of the second so the pair appears mirrored.
    std::unordered_set<const Net*> symNets;                 // every net in any pair
    std::unordered_map<const Net*, const SymPair*> secondToPair;  // second net -> pair
    std::unordered_map<const Net*, const SymPair*> netToPair;     // either net -> its pair
    std::unordered_map<const Net*, const SymPair*> firstToPair;   // first net -> pair
    std::unordered_set<const Net*> exactFirst;                    // first nets routed clear of the mirrored obstacles
    for (auto& sp : _sympairs) {
      symNets.insert(sp.first);
      symNets.insert(sp.second);
      firstToPair[sp.first] = &sp;
      secondToPair[sp.second] = &sp;
      netToPair[sp.first] = &sp;
      netToPair[sp.second] = &sp;
    }
    auto mirrorRect = [](const Geom::Rect& r, const bool vert, const int pos) -> Geom::Rect {
      if (vert) return Geom::Rect(2 * pos - r.xmax(), r.ymin(), 2 * pos - r.xmin(), r.ymax());
      return Geom::Rect(r.xmin(), 2 * pos - r.ymax(), r.xmax(), 2 * pos - r.ymin());
    };
    auto mirrorShapes = [&](const Geom::LayerRects& in, const bool vert, const int pos) -> Geom::LayerRects {
      Geom::LayerRects out;
      for (auto& l : in)
        for (auto& r : l.second) out[l.first].push_back(mirrorRect(r, vert, pos));
      return out;
    };
    // the same about an axis given as twice its coordinate (self_symmetric_nets), exact on a half-grid axis
    auto mirrorShapes2 = [&](const Geom::LayerRects& in, const bool vert, const long pos2) -> Geom::LayerRects {
      Geom::LayerRects out;
      for (auto& l : in)
        for (auto& r : l.second)
          out[l.first].push_back(vert ? Geom::Rect(pos2 - r.xmax(), r.ymin(), pos2 - r.xmin(), r.ymax())
                                      : Geom::Rect(r.xmin(), pos2 - r.ymax(), r.xmax(), pos2 - r.ymin()));
      return out;
    };
    std::unordered_map<const Net*, const SelfSym*> selfSymOf;
    for (auto& ss : _selfsyms) {
      selfSymOf[ss.net] = &ss;
      symNets.insert(ss.net);
    }
    // every pin shape of the net, mirrored, lands on one of its pins (on its layer)
    auto pinsMirrorOntoThemselves = [&](const Net* n, const bool vert, const long pos2) -> bool {
      using namespace boost::polygon::operators;
      std::map<int, PolySet> own;
      Geom::LayerRects shapes;
      for (auto& pin : n->pins())
        for (auto& p : pin->ports())
          for (auto& l : p->shapes())
            for (auto& r : l.second) {
              own[l.first] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
              shapes[l.first].push_back(r);
            }
      for (auto& l : mirrorShapes2(shapes, vert, pos2))
        for (auto& m : l.second) {
          PolySet ms;
          ms += PRect(m.xmin(), m.ymin(), m.xmax(), m.ymax());
          auto it = own.find(l.first);
          if (it == own.end() || bp::area(ms & it->second) <= 0) return false;
        }
      return true;
    };
    // a self-symmetric net's axis: as given, else its pins' bbox centre, vertical first; false if the pins do not
    // mirror onto themselves about it
    auto resolveSelfAxis = [&](const SelfSym& ss, bool& vert, long& pos2) -> bool {
      const Geom::Rect& b = pinBBox(ss.net);
      if (ss.orient != 0) {
        vert = ss.orient == 1;
        pos2 = ss.pos2;
        return pinsMirrorOntoThemselves(ss.net, vert, pos2);
      }
      for (const bool v : {true, false}) {
        vert = v;
        pos2 = v ? static_cast<long>(b.xmin()) + b.xmax() : static_cast<long>(b.ymin()) + b.ymax();
        if (pinsMirrorOntoThemselves(ss.net, vert, pos2)) return true;
      }
      return false;
    };
    // Mirror axis for a pair: explicit override, else inferred from the two nets'
    // pin-bbox centres (the larger centre offset picks the axis orientation).
    auto resolveAxis = [&](const SymPair& sp, bool& vert, int& pos) {
      if (sp.orient == 1) { vert = true;  pos = sp.pos; return; }
      if (sp.orient == 2) { vert = false; pos = sp.pos; return; }
      const Geom::Rect& ba = pinBBox(sp.first);
      const Geom::Rect& bb = pinBBox(sp.second);
      const long dx = std::labs(static_cast<long>(ba.xcenter()) - bb.xcenter());
      const long dy = std::labs(static_cast<long>(ba.ycenter()) - bb.ycenter());
      if (dx >= dy) { vert = true;  pos = (ba.xcenter() + bb.xcenter()) / 2; }
      else          { vert = false; pos = (ba.ycenter() + bb.ycenter()) / 2; }
    };
    // A victim routes after its aggressors, so that their metal is there to avoid when it is routed. Moves each
    // victim to just after its last aggressor; a cycle of avoid lists stops after one sweep per net.
    auto enforceAvoidOrder = [&](NetsVec& order) {
      if (!anyAvoid) return;
      for (size_t sweep = 0; sweep < order.size(); ++sweep) {
        bool moved = false;
        for (size_t i = 0; i < order.size() && !moved; ++i) {
          size_t last = i;
          for (const Net* a : order[i]->aggressors()) {
            auto it = std::find(order.begin(), order.end(), a);
            if (it != order.end()) last = std::max(last, static_cast<size_t>(it - order.begin()));
          }
          if (last > i) {
            Net* v = order[i];
            order.erase(order.begin() + i);
            order.insert(order.begin() + last, v);
            moved = true;
          }
        }
        if (!moved) return;
      }
      COUT << "COUPLING module " << _name << " : avoid lists form a cycle; routing order left as it stands\n";
    };
    // Keep each pair's first net ahead of its second in the routing order so the
    // guide (the first net's mirrored route) exists when the second is routed.
    bool symGrouped = !_selfsyms.empty() && _routeorder.empty();
    auto enforceSymOrder = [&](NetsVec& order) {
      for (auto& sp : _sympairs) {
        auto ita = std::find(order.begin(), order.end(), sp.first);
        auto itb = std::find(order.begin(), order.end(), sp.second);
        if (ita == order.end() || itb == order.end() || itb > ita) continue;
        Net* b = *itb;
        order.erase(itb);
        ita = std::find(order.begin(), order.end(), sp.first);
        order.insert(ita + 1, b);
      }
      // with self-symmetric nets too, the symmetric nets go first -- pairs, then self-symmetric nets -- while the
      // axis is free: a pair crossing it needs room there for its crossover, and a self-symmetric net, drawn as a
      // half and its mirror, keeps exact symmetry around the pair. strong_arm_latch: with CLK and TAIL ahead of
      // OUTN/OUTP, or VDD and VSS, OUTP's crossover did not close and the block took three attempts; in this
      // order it routes in one. Without self-symmetric nets, or with a routing_order given, it is left as it was.
      // The reorder loop gives the grouping up (symGrouped = false) for a net it cannot move up otherwise.
      if (!symGrouped) return;
      NetsVec pairs, selfs, rest;
      for (Net* n : order) {
        bool inPair = false;
        for (auto& sp : _sympairs) inPair |= (n == sp.first || n == sp.second);
        (inPair ? pairs : selfSymOf.count(n) ? selfs : rest).push_back(n);
      }
      order = pairs;
      order.insert(order.end(), selfs.begin(), selfs.end());
      order.insert(order.end(), rest.begin(), rest.end());
    };

    // Generous super-set of a net's A* search box (pin bbox +50% + bloat*4); the
    // parPad term covers the bloat with room to spare, so an obstacle/pin outside
    // this box provably cannot overlap the search and is safe to drop.
    auto searchBox = [&](size_t i) -> Geom::Rect {
      Geom::Rect b = pinBBox(nets[i]);
      if (b.valid()) b = b.bloatby(b.width() + parPad * 8, b.height() + parPad * 8);
      return b;
    };

    Geom::LayerRects escapeReserve;
    {
      std::vector<Escape::Pin> epins;
      std::vector<char> isPort;
      int netid = 0;
      const bool reserveEx = router.reserveExcluded();
      for (auto& nv : nets) {
        const bool outwardPort = (nv->pins().size() == 1 && _pins.count(nv->name()) > 0);
        const bool keepOut = reserveEx && nv->excluded();   // a net a later pass routes: keep its pins reachable
        if ((!nv->excluded() && (nv->pins().size() >= 2 || outwardPort)) || keepOut) {
          for (auto& pin : nv->pins()) {
            Escape::Pin ep;
            ep.name = _name + SEPARATOR + pin->name();
            ep.net = netid;
            for (auto& port : pin->ports())
              for (auto& l : port->shapes())
                for (auto& r : l.second) ep.shapes[l.first].push_back(r);
            if (!ep.shapes.empty()) {
              epins.push_back(std::move(ep));
              isPort.push_back((outwardPort || keepOut) ? 1 : 0);
            }
          }
        }
        ++netid;
      }
      if (!epins.empty()) {
        Escape::LayerModel lm;
        lm.minLayer = router.minLayer();
        lm.maxLayer = router.maxLayer();
        lm.width   = [&router](int z) { return std::max(router.baseWidthX(z), router.baseWidthY(z)); };
        lm.space   = [&router](int z) { return std::max(router.baseSpaceX(z), router.baseSpaceY(z)); };
        lm.canUp   = [&router](int z) { return router.canViaUp(z); };
        lm.canDown = [&router](int z) { return router.canViaDown(z); };
        lm.abutEscape = router.abutEscape();
        if (router.satPoint() || reserveEx) {
          lm.viaPads = [&router](int z, bool up) { return router.viaPadPairs(z, up); };
          lm.step    = [&router](int z) { return std::max(1, router.escapeCellSize(z)); };
        }
        lm.greedy = reserveEx;
        std::vector<Escape::Chosen> chosen;
        if (Escape::feasible(epins, _obstacles, lm, nullptr, nullptr, &chosen) || reserveEx) {
          for (const auto& c : chosen) {
            if (c.pin < isPort.size() && isPort[c.pin]) {
              // Reserve only what one escape actually needs, not the whole pin: a
              // via-up candidate's footprint is the entire pin rect on the layer
              // above, and holding all of that hostage costs far more routing
              // resource than the port needs and pushes other nets onto higher
              // layers. A landing box one routing width across, centred in the
              // footprint, keeps exactly one escape alive and frees the rest.
              Geom::Rect fp = c.fp;
              const int wz = std::max(router.baseWidthX(c.layer), router.baseWidthY(c.layer));
              if (c.srcLayer >= 0) escapeReserve[c.srcLayer].push_back(c.srcFp);   // a via: both pads, full size
              else if (fp.width() > wz || fp.height() > wz) {
                const int hx = std::min(fp.width(),  wz) / 2;
                const int hy = std::min(fp.height(), wz) / 2;
                const int cx = fp.xcenter(), cy = fp.ycenter();
                fp = Geom::Rect(cx - hx, cy - hy, cx + hx, cy + hy);
              }
              escapeReserve[c.layer].push_back(fp);
              COUT_AT(LogLevel::NET) << "reserving escape for port " << epins[c.pin].name
                   << " : layer " << c.layer << ' ' << fp.str()
                   << " (of " << c.fp.str() << ")\n";
            }
          }
        }
      }
    }
    // What this module's own nets must keep clear: the real obstacles plus the
    // escapes reserved above. _obstacles itself is left untouched.
    Geom::LayerRects routeObstacles = _obstacles;
    Geom::MergeLayerRects(routeObstacles, escapeReserve);

    std::map<int, Geom::RTree2D> obsTree;
    for (auto& lr : routeObstacles) obsTree.emplace(lr.first, lr.second);
    auto queryObs = [&](const Geom::Rect& box) -> Geom::LayerRects {
      Geom::LayerRects out;
      for (auto& lt : obsTree) {
        Geom::Rects hits;
        lt.second.search(hits, box);
        if (!hits.empty()) out[lt.first] = std::move(hits);
      }
      return out;
    };
    // A pair's net keeps clear of the obstacles' mirror image too, so that its partner can follow its own mirror
    // image. That is a wish and not a rule: a net the mirror image leaves open is routed again without it
    // (in routeBatch below), which is what withMirror = false is for.
    auto mirrorsObstacles = [&](size_t i) -> bool {
      return !nets[i]->isDetour() && nets[i]->routable() && searchBox(i).valid() && netToPair.count(nets[i]) > 0;
    };
    auto netObstacles = [&](size_t i, const bool withMirror = true) -> Geom::LayerRects {
      Geom::Rect box = searchBox(i);
      if (nets[i]->isDetour() || !nets[i]->routable() || !box.valid())
        return routeObstacles;
      Geom::LayerRects out = queryObs(box);
      auto pit = netToPair.find(nets[i]);
      if (withMirror && pit != netToPair.end()) {
        bool vert; int pos;
        resolveAxis(*pit->second, vert, pos);
        Geom::Rect mbox = mirrorRect(box, vert, pos);
        Geom::MergeLayerRects(out, mirrorShapes(queryObs(mbox), vert, pos));
      }
      return out;
    };

    // All pins indexed once (pin-only ports, before any routing) so the per-net
    // unrouted-pin obstacle set can be gathered by an R-tree query of the net's
    // search box instead of scanning every other net (O(N) per net -> O(N^2)).
    // Equivalent to the exact scan: pins outside the box never overlap the
    // search, and a net already routed has its pins in the routed set (l1) too.
    Geom::LayerRects allPins;
    for (auto n : nets)
      for (auto virt : {true, false})
        for (auto& pin : (virt ? n->virtualpins() : n->pins()))
          for (auto& p : pin->ports())
            for (auto& l : p->shapes())
              for (auto& r : l.second) allPins[l.first].push_back(r);
    std::map<int, Geom::RTree2D> pinTree;
    for (auto& lr : allPins) pinTree.emplace(lr.first, lr.second);

    // Exact full scan (used for detour nets, whose search box is not bounded by
    // the pin bbox, and as a fallback): pins of every net after pi, plus excluded
    // nets before it.
    auto exactUnrouted = [&](size_t pi, Geom::LayerRects& u) {
      for (size_t k = 0; k < nets.size(); ++k) {
        if (k == pi) continue;
        if (k < pi && !nets[k]->excluded()) continue;  // already in the routed set
        for (auto virt : {true, false})
          for (auto& pin : (virt ? nets[k]->virtualpins() : nets[k]->pins()))
            for (auto& p : pin->ports())
              Geom::MergeLayerRects(u, p->shapes());
      }
    };

    auto buildUnrouted = [&](size_t pi, bool addAdj) -> Geom::LayerRects {
      Geom::LayerRects u;
      Geom::Rect box = searchBox(pi);
      // The adjacency retry projects this set's M1 pins onto M1+1, which would
      // amplify the (otherwise harmless) redundant pins the spatial query adds,
      // so use the exact set whenever that projection is in play.
      if (nets[pi]->isDetour() || addAdj || !box.valid()) {
        exactUnrouted(pi, u);
      } else {
        // own pins must not become obstacles for the net routing to them
        std::set<std::tuple<int, int, int, int, int>> self;
        for (auto virt : {true, false})
          for (auto& pin : (virt ? nets[pi]->virtualpins() : nets[pi]->pins()))
            for (auto& p : pin->ports())
              for (auto& l : p->shapes())
                for (auto& r : l.second)
                  self.emplace(l.first, r.xmin(), r.ymin(), r.xmax(), r.ymax());
        for (auto& lt : pinTree) {
          Geom::Rects hits;
          lt.second.search(hits, box);
          for (auto& r : hits)
            if (!self.count(std::make_tuple(lt.first, r.xmin(), r.ymin(), r.xmax(), r.ymax())))
              u[lt.first].push_back(r);
        }
      }
      if (addAdj && m1Layer >= 0 && layerName(m1Layer + 1)[0] == 'M') {
        auto itm1 = u.find(m1Layer);
        if (itm1 != u.end() && !itm1->second.empty()) {
          const int adjSpace = std::max(router.baseSpaceX(m1Layer + 1),
                                        router.baseSpaceY(m1Layer + 1));
          Geom::Rects own;      // this net's own M1 pin footprints = its landing pads
          for (auto virt : {true, false})
            for (auto& pin : (virt ? nets[pi]->virtualpins() : nets[pi]->pins()))
              for (auto& p : pin->ports()) {
                auto sit = p->shapes().find(m1Layer);
                if (sit != p->shapes().end())
                  own.insert(own.end(), sit->second.begin(), sit->second.end());
              }
          auto& adj = u[m1Layer + 1];
          for (auto& r : itm1->second) {
            bool blocksOwnVia = false;
            for (auto& o : own) {
              if (o.bloatby(adjSpace).overlaps(r, true)) { blocksOwnVia = true; break; }
            }
            if (!blocksOwnVia) adj.push_back(r);
          }
        }
      }
      return u;
    };

    auto applyDebug = [&](Router::Router& r, size_t i) {
      r.setEnableDebug(debugnet.count(_name + "__" + nets[i]->name())
                       || debugnet.count(nets[i]->name())
                       || debugnet.count(_name));
    };

    auto buildBatches = [&]() -> std::vector<std::vector<size_t>> {
      std::vector<std::vector<size_t>> batches;
      const size_t N = nets.size();
      const size_t pinned = _routeorder.size();
      if (router.threads() <= 1) {
        for (size_t i = 0; i < N; ++i) batches.push_back({i});
        return batches;
      }
      auto mustSingleton = [&](size_t i) {
        return i < pinned || nets[i]->excluded() || nets[i]->isDetour()
            || !nets[i]->routable() || symNets.count(nets[i]);
      };
      std::vector<Geom::Rect> boxOf(N);
      for (size_t i = 0; i < N; ++i) {
        Geom::Rect b = pinBBox(nets[i]);
        if (b.valid()) b = b.bloatby(b.width() / 2 + parPad, b.height() / 2 + parPad);
        boxOf[i] = b;
      }
      size_t i = 0;
      while (i < N) {
        if (mustSingleton(i)) { batches.push_back({i}); ++i; continue; }
        std::vector<size_t> batch{i};
        size_t j = i + 1;
        while (j < N && !mustSingleton(j)) {
          bool disjoint = true;
          for (size_t idx : batch)
            if (boxOf[j].overlaps(boxOf[idx])) { disjoint = false; break; }
          if (!disjoint) break;
          batch.push_back(j);
          ++j;
        }
        batches.push_back(std::move(batch));
        i = j;
      }
      return batches;
    };

    // -hardsym, first net: also keep clear of the mirror of every other net's metal and pins, so that its own mirror
    // is legal for the partner. The partner's pins are left out of the mirrored set: their mirror is this net's own.
    auto routeFirstExact = [&](size_t i, const SymPair& sp, const Geom::LayerRects& routed,
                               const Geom::LayerRects& unrouted, const Geom::LayerRects& obs) -> bool {
      bool vert; int pos;
      resolveAxis(sp, vert, pos);
      std::set<std::tuple<int, int, int, int, int>> partner;
      for (auto virt : {true, false})
        for (auto& pin : (virt ? sp.second->virtualpins() : sp.second->pins()))
          for (auto& p : pin->ports())
            for (auto& l : p->shapes())
              for (auto& r : l.second) partner.emplace(l.first, r.xmin(), r.ymin(), r.xmax(), r.ymax());
      Geom::LayerRects others;
      for (auto& l : unrouted)
        for (auto& r : l.second)
          if (!partner.count(std::make_tuple(l.first, r.xmin(), r.ymin(), r.xmax(), r.ymax()))) others[l.first].push_back(r);
      Geom::LayerRects l1 = routed, l2 = unrouted;
      Geom::MergeLayerRects(l1, mirrorShapes(routed, vert, pos));
      Geom::MergeLayerRects(l2, mirrorShapes(others, vert, pos));
      nets[i]->route(router, l1, l2, obs, true, _uu, _bbox, _name);
      if (!nets[i]->unrouted()) { exactFirst.insert(nets[i]); return true; }
      exactFirst.erase(nets[i]);
      COUT_AT(LogLevel::NET) << "exact symmetry : " << nets[i]->name() << " does not route clear of the mirrored obstacles; routing the pair as before\n";
      nets[i]->clearRoutes();
      return false;
    };
    // -hardsym, second net: its partner's exact mirror, if that keeps clear of the partner and reaches every pin
    auto installMirror = [&](size_t i, const SymPair& sp) -> bool {
      bool vert; int pos;
      resolveAxis(sp, vert, pos);
      const Net* a = sp.first;
      const Geom::LayerRects m = mirrorShapes(a->routeShapes(), vert, pos);
      std::string why;
      for (auto& l : m) {
        auto it = a->routeShapesWithPins().find(l.first);
        if (it == a->routeShapesWithPins().end() || !why.empty()) continue;
        const long sx = router.drcSpaceX(l.first), sy = router.drcSpaceY(l.first);
        for (auto& q : l.second) {
          for (auto& p : it->second) {
            const long gx = std::max(p.xmin() - q.xmax(), q.xmin() - p.xmax());
            const long gy = std::max(p.ymin() - q.ymax(), q.ymin() - p.ymax());
            if (gx < sx && gy < sy) { why = "within spacing of " + a->name() + " on " + layerName(l.first); break; }
          }
          if (!why.empty()) break;
        }
      }
      if (why.empty()) {
        for (auto& pin : nets[i]->pins()) {
          bool hit = false;
          for (auto& p : pin->ports())
            for (auto& l : p->shapes()) {
              auto it = m.find(l.first);
              if (it == m.end()) continue;
              for (auto& r : l.second)
                for (auto& q : it->second)
                  hit |= r.xmin() <= q.xmax() && q.xmin() <= r.xmax() && r.ymin() <= q.ymax() && q.ymin() <= r.ymax();
            }
          if (!hit) { why = "misses pin " + pin->name(); break; }
        }
      }
      if (!why.empty()) {
        COUT_AT(LogLevel::NET) << "exact symmetry : mirror of " << a->name() << " not used for " << nets[i]->name() << " (" << why
             << "); routing it under the guide\n";
        return false;
      }
      nets[i]->setRoute(m, a->wirelength());
      COUT << "SYMMETRY module=" << _name << " pair=" << a->name() << ',' << nets[i]->name() << " axis="
           << (vert ? "V:" : "H:") << pos << " maxdev=0 meandev=0 mirrored=1 exact\n";
      return true;
    };

    // A pair can be exactly mirrored only if the placement mirrored its pins (each of the second net's pins overlaps
    // the mirror of one of the first's) and the first net's pins lie on one side of the axis: a net that has to cross
    // the axis meets its own mirror there.
    std::unordered_map<const SymPair*, bool> mirrorable;
    std::unordered_map<const SymPair*, bool> crossable;   // pins mirrored, but the first net's straddle the axis
    auto canMirror = [&](const SymPair& sp) -> bool {
      auto it = mirrorable.find(&sp);
      if (it != mirrorable.end()) return it->second;
      bool vert; int pos;
      resolveAxis(sp, vert, pos);
      using namespace boost::polygon::operators;
      bool ok = sp.first->routable() && sp.second->routable(), lo = false, hi = false;
      for (auto& pin : sp.first->pins())
        for (auto& p : pin->ports())
          for (auto& l : p->shapes())
            for (auto& r : l.second) {
              lo |= vert ? r.xmin() < pos : r.ymin() < pos;
              hi |= vert ? r.xmax() > pos : r.ymax() > pos;
            }
      const bool straddle = lo && hi;
      for (auto& pb : sp.second->pins()) {
        if (!ok) break;
        std::map<int, PolySet> b;
        for (auto& p : pb->ports())
          for (auto& l : p->shapes())
            for (auto& r : l.second) b[l.first] += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        bool held = false;
        for (auto& pa : sp.first->pins()) {
          for (auto& p : pa->ports())
            for (auto& l : p->shapes())
              for (auto& r : l.second) {
                const Geom::Rect m = mirrorRect(r, vert, pos);
                PolySet ms;
                ms += PRect(m.xmin(), m.ymin(), m.xmax(), m.ymax());
                auto bt = b.find(l.first);
                if (bt != b.end() && bp::area(ms & bt->second) > 0) held = true;
              }
          if (held) break;
        }
        ok = held;
      }
      crossable[&sp] = ok && straddle;
      if (ok && straddle) {
        ok = false;
        COUT_AT(LogLevel::NET) << "exact symmetry : pair " << sp.first->name() << ',' << sp.second->name()
             << " crosses the axis; the second net is the first's mirror with a crossover where they meet\n";
      } else if (!ok && sp.first->routable() && sp.second->routable()) {
        COUT_AT(LogLevel::NET) << "exact symmetry : pair " << sp.first->name() << ',' << sp.second->name()
             << " is not mirrorable (pins not mirrored); routed under the guide\n";
      }
      return mirrorable[&sp] = ok;
    };
    auto canCrossMirror = [&](const SymPair& sp) -> bool { canMirror(sp); return crossable[&sp]; };

    // A pair that crosses its axis: the second net is the first's mirror less what comes within spacing of the
    // first net; the pieces kept are temporary targets, and its search bridges them into the crossover.
    auto installCrossMirror = [&](size_t i, const SymPair& sp, const Geom::LayerRects& routed,
                                  const Geom::LayerRects& unrouted, const Geom::LayerRects& obs) -> bool {
      bool vert; int pos;
      resolveAxis(sp, vert, pos);
      const Net* a = sp.first;
      const Geom::LayerRects m = mirrorShapes(a->routeShapes(), vert, pos);
      // the mirror less the first net's metal grown by spacing: a wire is clipped (slivers narrower than a wire go),
      // a cut that would be clipped goes whole. Metals first: a cut also goes unless the metal kept on both layers
      // it joins covers it, or a cut whose own metal was clipped away would sit on the first net's wire
      using namespace boost::polygon::operators;
      Geom::LayerRects kept;
      size_t dropped = 0, total = 0;
      for (const bool cuts : {false, true})
      for (auto& l : m) {
        const bool metal = l.first <= router.topMetalLayer();
        if (metal == cuts) continue;
        auto it = a->routeShapesWithPins().find(l.first);
        const int sx = router.drcSpaceX(l.first), sy = router.drcSpaceY(l.first);
        const int wmin = metal ? std::min(router.baseWidthX(l.first), router.baseWidthY(l.first)) : 0;
        PolySet keepout;
        if (it != a->routeShapesWithPins().end())
          for (auto& p : it->second) keepout += PRect(p.xmin() - sx, p.ymin() - sy, p.xmax() + sx, p.ymax() + sy);
        std::vector<PolySet> joined;
        if (!metal)
          for (int z = 0; z <= router.topMetalLayer(); ++z) {
            if (!router.viaJoins(l.first, z)) continue;
            joined.emplace_back();
            auto k = kept.find(z);
            if (k != kept.end()) for (auto& r : k->second) joined.back() += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
          }
        for (auto& q : l.second) {
          ++total;
          PolySet qs;
          qs += PRect(q.xmin(), q.ymin(), q.xmax(), q.ymax());
          PolySet rest = qs - keepout;
          bool whole = bp::area(rest) == bp::area(qs);
          for (auto& j : joined) {
            PolySet on = qs & j;
            whole = whole && bp::area(on) == bp::area(qs);
          }
          if (whole) { kept[l.first].push_back(q); continue; }
          ++dropped;
          if (!metal) continue;
          PRects rr;
          get_rectangles(rr, rest);
          for (auto& r : rr)
            if (std::min(bp::xh(r) - bp::xl(r), bp::yh(r) - bp::yl(r)) >= wmin)
              kept[l.first].emplace_back(bp::xl(r), bp::yl(r), bp::xh(r), bp::yh(r));
        }
      }
      // one temporary target per connected piece of what is kept
      std::vector<Geom::LayerRects> pieces;
      {
        std::vector<std::pair<int, Geom::Rect>> all;
        for (auto& l : kept) for (auto& r : l.second) all.emplace_back(l.first, r);
        std::vector<int> par(all.size());
        for (size_t k = 0; k < all.size(); ++k) par[k] = static_cast<int>(k);
        std::function<int(int)> find = [&](int k) { return par[k] == k ? k : par[k] = find(par[k]); };
        for (size_t u = 0; u < all.size(); ++u)
          for (size_t v = u + 1; v < all.size(); ++v) {
            const auto& ru = all[u].second; const auto& rv = all[v].second;
            const bool touch = ru.xmin() <= rv.xmax() && rv.xmin() <= ru.xmax() && ru.ymin() <= rv.ymax() && rv.ymin() <= ru.ymax();
            const int zu = all[u].first, zv = all[v].first;
            // same layer, or a via layer and a metal it joins (layer numbering: metals then cuts, adjacent in the LEF)
            if (touch && (zu == zv || router.viaJoins(zu, zv))) par[find(static_cast<int>(u))] = find(static_cast<int>(v));
          }
        std::map<int, size_t> idx;
        for (size_t k = 0; k < all.size(); ++k) {
          const int root = find(static_cast<int>(k));
          if (!idx.count(root)) { idx[root] = pieces.size(); pieces.emplace_back(); }
          pieces[idx[root]][all[k].first].push_back(all[k].second);
        }
      }
      std::vector<const Pin*> temp;
      for (auto& pc : pieces) temp.push_back(nets[i]->addTempVirtualPin(pc));
      COUT_AT(LogLevel::NET) << "crossover mirror : " << nets[i]->name() << " from " << a->name() << " : " << (total - dropped)
           << " of " << total << " mirrored shape(s) kept whole, the rest clipped, " << pieces.size()
           << " piece(s); routing the crossover\n";
      nets[i]->route(router, routed, unrouted, obs, true, _uu, _bbox, _name);
      for (auto* p : temp) nets[i]->removeVirtualPin(p);
      if (nets[i]->unrouted()) {
        COUT_AT(LogLevel::NET) << "crossover mirror : " << nets[i]->name() << " did not close; routing it under the guide\n";
        nets[i]->clearRoutes();
        return false;
      }
      using namespace boost::polygon::operators;
      double on = 0, all = 0;
      for (auto& l : nets[i]->routeShapes()) {
        PolySet mine, theirs;
        for (auto& r : l.second) mine += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        auto it = m.find(l.first);
        if (it != m.end()) for (auto& r : it->second) theirs += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
        all += static_cast<double>(bp::area(mine));
        PolySet both = mine & theirs;
        on += static_cast<double>(bp::area(both));
      }
      COUT << "SYMMETRY module=" << _name << " pair=" << a->name() << ',' << nets[i]->name() << " axis="
           << (vert ? "V:" : "H:") << pos << " maxdev=0 meandev=0 mirrored=" << (all > 0 ? on / all : 1.0)
           << " crossover\n";
      return true;
    };

    // -hardsym, a self-symmetric net: route one half -- the pins on one side of the axis and those across it --
    // clear of the mirror of every obstacle, then add that half's mirror. The halves meet on the pins across the
    // axis, so a net with none is routed as usual; so is one whose half does not route.
    auto routeSelfSym = [&](size_t i, const SelfSym& ss, const Geom::LayerRects& routed,
                            const Geom::LayerRects& unrouted, const Geom::LayerRects& obs) -> bool {
      Net* n = nets[i];
      bool vert; long pos2;
      if (!n->routable() || !n->virtualpins().empty()) return false;
      if (!resolveSelfAxis(ss, vert, pos2)) {
        COUT_AT(LogLevel::NET) << "self symmetry : " << n->name() << " : its pins do not mirror onto themselves"
             << (ss.orient ? " about the given axis" : "") << "; routed as usual\n";
        return false;
      }
      std::ostringstream ax;
      ax << (vert ? "V:" : "H:") << pos2 / 2 << ((pos2 % 2) ? ".5" : "");
      const PinSet full = n->pins();
      PinSet half;
      size_t across = 0;
      for (auto* pin : full) {
        bool lo = false, hi = false;
        for (auto& p : pin->ports())
          for (auto& l : p->shapes())
            for (auto& r : l.second) {
              lo |= 2L * (vert ? r.xmin() : r.ymin()) < pos2;
              hi |= 2L * (vert ? r.xmax() : r.ymax()) > pos2;
            }
        if (lo) half.insert(pin);
        if (lo && hi) ++across;
      }
      if (!across || half.size() < 2) {
        COUT_AT(LogLevel::NET) << "self symmetry : " << n->name() << " axis=" << ax.str()
             << (across ? " : one pin, nothing to route on a side" : " : no pin across the axis")
             << "; routed as usual\n";
        return false;
      }
      Geom::LayerRects l1 = routed, l2 = unrouted, l3 = obs;
      Geom::MergeLayerRects(l1, mirrorShapes2(routed, vert, pos2));
      Geom::MergeLayerRects(l2, mirrorShapes2(unrouted, vert, pos2));
      Geom::MergeLayerRects(l3, mirrorShapes2(obs, vert, pos2));
      n->setPins(half);
      n->route(router, l1, l2, l3, true, _uu, _bbox, _name);
      n->setPins(full);
      if (n->unrouted()) {
        COUT_AT(LogLevel::NET) << "self symmetry : " << n->name() << " axis=" << ax.str()
             << " : its half does not route clear of the mirrored obstacles; routed as usual\n";
        n->clearRoutes();
        return false;
      }
      const Geom::LayerRects halfShapes = n->routeShapes();
      n->setRoute(mirrorShapes2(halfShapes, vert, pos2), 2 * n->wirelength());
      COUT << "SYMMETRY module=" << _name << " self=" << n->name() << " axis=" << ax.str() << " pins=" << full.size()
           << " half=" << half.size() << " across=" << across << " mirrored=1 exact\n";
      return true;
    };

    auto routeBatch = [&](const std::vector<size_t>& batch,
                          const Geom::LayerRects& routedSnapshot,
                          const std::vector<Geom::LayerRects>& unroutedSets,
                          const std::vector<Geom::LayerRects>& obsSets) {
      // A singleton batch (the only kind when threads <= 1) routes inline on the
      // shared main router, preserving exact sequential semantics.
      if (batch.size() == 1) {
        size_t i = batch[0];
        router.setNetName(nets[i]->name());
        applyDebug(router, i);
        if (router.hardSymmetry()) {
          auto ssit = selfSymOf.find(nets[i]);
          if (ssit != selfSymOf.end() &&
              routeSelfSym(i, *ssit->second, routedSnapshot, unroutedSets[0], obsSets[0])) return;
          auto fit = firstToPair.find(nets[i]);
          if (fit != firstToPair.end() && (canMirror(*fit->second) || canCrossMirror(*fit->second)) &&
              routeFirstExact(i, *fit->second, routedSnapshot, unroutedSets[0], obsSets[0])) return;
          if (fit != firstToPair.end()) exactFirst.erase(nets[i]);
          auto hit = secondToPair.find(nets[i]);
          if (hit != secondToPair.end() && exactFirst.count(hit->second->first)) {
            if (canMirror(*hit->second) && installMirror(i, *hit->second)) return;
            if (canCrossMirror(*hit->second) &&
                installCrossMirror(i, *hit->second, routedSnapshot, unroutedSets[0], obsSets[0])) return;
          }
        }
        // If this net is the second of a symmetric pair and its partner routed,
        // install the mirrored partner route as an A* guide.
        bool vert = true; int pos = 0; bool guided = false;
        Geom::LayerRects mirror;
        auto sit = secondToPair.find(nets[i]);
        if (sit != secondToPair.end() && !sit->second->first->routeShapes().empty()) {
          resolveAxis(*sit->second, vert, pos);
          mirror = mirrorShapes(sit->second->first->routeShapes(), vert, pos);
          router.setGuide(mirror, _devweight * router.baseUnitCost());
          guided = true;
          COUT_AT(LogLevel::NET) << "symmetric net : routing " << nets[i]->name() << " guided by "
               << sit->second->first->name() << " mirrored about "
               << (vert ? "V:" : "H:") << pos << '\n';
        }
        nets[i]->route(router, routedSnapshot, unroutedSets[0], obsSets[0],
                       true, _uu, _bbox, _name);
        // a pair's net that the obstacles' mirror image leaves open: once more, clear of the real obstacles only
        // (a pair's net is always a batch of its own, so this is the one place)
        if (nets[i]->unrouted() && mirrorsObstacles(i)) {
          COUT_AT(LogLevel::NET) << "symmetric net : " << nets[i]->name()
               << " is left open clear of the mirrored obstacles; routing it clear of the real obstacles only\n";
          nets[i]->clearRoutes();
          nets[i]->route(router, routedSnapshot, unroutedSets[0], netObstacles(i, false), true, _uu, _bbox, _name);
        }
        if (guided) {
          double maxdev = 0, sumdev = 0; long cnt = 0;
          for (auto& l : nets[i]->routeShapes())
            for (auto& r : l.second) {
              double d = router.guideDeviation(r.xcenter(), r.ycenter(), l.first);
              maxdev = std::max(maxdev, d); sumdev += d; ++cnt;
            }
          // share of the net's metal on its partner's mirror image, layer for layer
          using namespace boost::polygon::operators;
          double on = 0, all = 0;
          for (auto& l : nets[i]->routeShapes()) {
            PolySet mine, theirs;
            for (auto& r : l.second) mine += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
            auto it = mirror.find(l.first);
            if (it != mirror.end())
              for (auto& r : it->second) theirs += PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax());
            all += static_cast<double>(bp::area(mine));
            PolySet both = mine & theirs;
            on += static_cast<double>(bp::area(both));
          }
          COUT << "SYMMETRY module=" << _name << " pair=" << sit->second->first->name()
               << ',' << nets[i]->name() << " axis=" << (vert ? "V:" : "H:") << pos
               << " maxdev=" << maxdev << " meandev=" << (cnt ? sumdev / cnt : 0.0)
               << " mirrored=" << (all > 0 ? on / all : 1.0) << '\n';
          router.clearGuide();
        }
        return;
      }

      std::queue<size_t> q;                 // positions within 'batch'
      for (size_t bi = 0; bi < batch.size(); ++bi) q.push(bi);
      pthread_mutex_t qlock;
      pthread_mutex_init(&qlock, nullptr);
      std::mutex logmtx;                     // guards the real log sink

      const int nworkers = std::min<int>(router.threads(),
                                         static_cast<int>(batch.size()));
      std::vector<std::thread> workers;
      // Each worker catches its own exceptions rather than letting them escape
      // the thread entry function (which would call std::terminate()); the
      // first one seen is rethrown on the main thread once every worker has
      // been joined.
      std::vector<std::exception_ptr> workerExceptions(nworkers);
      try {
        for (int w = 0; w < nworkers; ++w) {
          workers.emplace_back([&, w]() {
            std::ostringstream tlog;
            setThreadLog(&tlog);
            auto flush = [&]() {
              std::lock_guard<std::mutex> lk(logmtx);
              std::cout << tlog.str();
              tlog.str("");
            };
            try {
              {
                Router::Router myrouter(router.layerInfo());
                myrouter.setuu(_uu);
                myrouter.setModName(_name);
                myrouter.setusepinwidth((_usepinwidth == 1) ? true : false);
                myrouter.setMaxExpansions(router.maxExpansions());
                myrouter.setDeadlineNs(router.deadlineNs());
                myrouter.setEscapePitchMul(router.escapePitchMul());
                myrouter.setPruneEscapes(router.pruneEscapes());
                myrouter.setViaAlign(router.viaAlign());
                myrouter.setAbutEscape(router.abutEscape());
                myrouter.setMaxSeedPolys(router.maxSeedPolys());
                myrouter.setSeedPolysAlways(router.seedPolysAlways());
                myrouter.setCornerEscape(router.cornerEscape());
                myrouter.setRelaxViaEscape(router.relaxViaEscape());
                myrouter.setDumpOpenNets(router.dumpOpenNets());
                flush();
                for (;;) {
                  pthread_mutex_lock(&qlock);
                  if (q.empty()) { pthread_mutex_unlock(&qlock); break; }
                  size_t bi = q.front();
                  q.pop();
                  pthread_mutex_unlock(&qlock);

                  size_t i = batch[bi];
                  myrouter.setNetName(nets[i]->name());
                  applyDebug(myrouter, i);
                  nets[i]->route(myrouter, routedSnapshot, unroutedSets[bi], obsSets[bi], true, _uu, _bbox, _name);
                  flush();
                }
                {
                  // the clone did the searching; fold its work back so the
                  // reorder budget sees the whole block
                  std::lock_guard<std::mutex> lk(logmtx);
                  router.addModuleExpansions(myrouter.moduleExpansions());
                }
              }
              flush();
            } catch (...) {
              workerExceptions[w] = std::current_exception();
            }
            setThreadLog(nullptr);
          });
        }
      } catch (...) {
        // std::thread construction itself failed partway through the loop
        // (e.g. the OS thread-count ceiling); join every already-started
        // thread before propagating so none is destroyed while joinable.
        for (auto& t : workers) if (t.joinable()) t.join();
        pthread_mutex_destroy(&qlock);
        throw;
      }
      for (auto& t : workers) t.join();
      pthread_mutex_destroy(&qlock);
      for (auto& e : workerExceptions) {
        if (e) std::rethrow_exception(e);
      }
    };

    auto routeAllNets = [&](const bool addAdjObstacles) -> bool {
      enforceAvoidOrder(nets);
      if (!_sympairs.empty() || !_selfsyms.empty()) enforceSymOrder(nets);
      if (verboseAt(LogLevel::NET)) {
        COUT << "ROUTING_ORDER attempt=" << router.attemptNo()
             << " phase=" << (addAdjObstacles ? "adj-retry" : "base")
             << ' ' << Router::Router::attemptModeName(router.attemptNo()) << " : ";
        for (size_t i = 0; i < nets.size(); ++i) {
          if (i) COUT << ", ";
          COUT << nets[i]->name();
        }
        if (nets.empty()) COUT << "(none)";
        COUT << '\n';
      }
      Geom::LayerRects netObstaclesRouted;
      bool anyUnrouted{false};
      std::vector<std::vector<size_t>> batches = buildBatches();
      for (auto& batch : batches) {
        std::vector<Geom::LayerRects> unroutedSets(batch.size());
        std::vector<Geom::LayerRects> obsSets(batch.size());
        for (size_t bi = 0; bi < batch.size(); ++bi) {
          unroutedSets[bi] = buildUnrouted(batch[bi], addAdjObstacles);
          obsSets[bi] = netObstacles(batch[bi]);
        }

        routeBatch(batch, netObstaclesRouted, unroutedSets, obsSets);

        for (size_t bi = 0; bi < batch.size(); ++bi) {
          size_t i = batch[bi];
          if (nets[i]->routable() && nets[i]->unrouted()) anyUnrouted = true;
          if (!router.softWires()) Geom::MergeLayerRects(netObstaclesRouted, nets[i]->routeShapesWithPins());
          else Geom::MergeLayerRects(netObstaclesRouted, nets[i]->pinSnapshotShapes());   // ports hold the route too
        }
      }
      return anyUnrouted;
    };

    auto escapeCheck = [&](const char* when, const Geom::LayerRects* extra,
                           const bool portsOnly) -> std::set<Net*> {
      std::set<Net*> blockedNets;
      std::vector<Escape::Pin> epins;
      int netid = 0;
      for (auto& nv : nets) {
        const bool outwardPort = (nv->pins().size() == 1 && _pins.count(nv->name()) > 0);
        const bool want = portsOnly ? outwardPort : (nv->pins().size() >= 2 || outwardPort);
        if (!nv->excluded() && want) {
          for (auto& pin : nv->pins()) {
            Escape::Pin ep;
            ep.name = _name + SEPARATOR + pin->name();
            ep.net = netid;
            for (auto& port : pin->ports()) {
              for (auto& l : port->shapes()) {
                for (auto& r : l.second) ep.shapes[l.first].push_back(r);
              }
            }
            if (!ep.shapes.empty()) epins.push_back(std::move(ep));
          }
        }
        ++netid;
      }
      if (!epins.empty()) {
        Escape::LayerModel lm;
        lm.minLayer = router.minLayer();
        lm.maxLayer = router.maxLayer();
        lm.width   = [&router](int z) { return std::max(router.baseWidthX(z), router.baseWidthY(z)); };
        lm.space   = [&router](int z) { return std::max(router.baseSpaceX(z), router.baseSpaceY(z)); };
        lm.canUp   = [&router](int z) { return router.canViaUp(z); };
        lm.canDown = [&router](int z) { return router.canViaDown(z); };
        if (router.satPoint()) {
          lm.viaPads = [&router](int z, bool up) { return router.viaPadPairs(z, up); };
          lm.step    = [&router](int z) { return std::max(1, router.escapeCellSize(z)); };
        }
        std::vector<std::string> blocked;
        std::string reason;
        Geom::LayerRects obs = _obstacles;
        if (extra) Geom::MergeLayerRects(obs, *extra);
        Escape::Stats st;
        const bool ok = Escape::feasible(epins, obs, lm, &blocked, &reason, nullptr, &st);
        static const char* res[] = {"blocked", "inconclusive", "unsat", "sat"};
        COUT_AT(LogLevel::NET) << "pin escape SAT stats (" << when << ") : module=" << _name << " model="
             << (router.satPoint() ? "point" : "whole") << " pins=" << st.pins
             << " vars=" << st.vars << " clauses=" << st.clauses << " blocked_pins=" << st.blockedPins
             << " result=" << res[st.result + 2] << " seconds=" << st.seconds << '\n';
        if (ok) {
          COUT_AT(LogLevel::NET) << "pin escape SAT (" << when << ") : all " << epins.size() << " pins in "
               << _name << " have a guaranteed escape\n";
        } else {
          // a finding after the route; before it, one of every attempt's inputs
          const int lvl = std::string(when) == "post-route" ? LogLevel::RESULT : LogLevel::NET;
          COUT_AT(lvl) << "pin escape SAT (" << when << ") : " << _name << " is infeasible ("
                       << reason << ")\n";
          for (auto& b : blocked) {
            std::string netName;
            for (const auto& ep : epins) {
              if (ep.name == b) { blockedNets.insert(nets[ep.net]); netName = nets[ep.net]->name(); break; }
            }
            COUT_AT(lvl) << "  no escape for pin : " << b << (netName.empty() ? "" : " net " + netName) << '\n';
          }
        }
      }
      return blockedNets;
    };
    const std::set<Net*> satBlocked = escapeCheck("pre-route", nullptr, false);
    for (auto& n : _nets) n.second.setEscapeFlagged(satBlocked.count(&n.second) > 0);
    // The SAT check names, before anything is routed, the pins with no guaranteed
    // escape. Those nets are the ones the reorder loop will spend its passes
    // promoting; putting them first while the block is still empty gives them
    // the room up front. Stable, so the halfpm order survives within each group.
    if (router.satFirst() && !satBlocked.empty()) {
      const size_t pinned0 = _routeorder.size();
      std::stable_partition(nets.begin() + pinned0, nets.end(),
        [&satBlocked](const Net* n) { return satBlocked.count(const_cast<Net*>(n)) > 0; });
      COUT_AT(LogLevel::NET) << "module " << _name << " : " << satBlocked.size()
           << " net(s) with a pin the escape check could not clear, routing them first\n";
    }


    for (auto& n : _nets) n.second.snapshotRoutes();

    // single-pin (and excluded) nets have nothing to route, so they never count.
    auto countUnrouted = [&]() -> int {
      int c = 0;
      for (auto& n : _nets)
        if (!n.second.excluded() && n.second.routable() && n.second.unrouted()) ++c;
      return c;
    };

    // ---- rip-up and re-route (-ripup): mend the live routes where a net-ordering pass would route the whole block
    // again. A net left open is first routed on trial as if the other nets' wires were not there; their pins, the
    // wires right at those pins and the wires of the nets that may not move stay obstacles. The nets the trial
    // crosses are ripped up and routed again around it, each by this same means if it must be. Unless that leaves
    // fewer nets open, all of it is put back, so a rip-up never loses a net.
    // Measured on a public 72-transistor block (5 nets open after the first route): 3 levels and 2 retries close 4
    // of them, 4 and 3 all 5.
    static const int RIPUP_DEPTH = 4;          // a ripped-up net may rip up others in its turn, this many levels down
    static const int RIPUP_RETRIES = 3;        // further trials of one net, each going around the net the last one lost
    auto ripup = [&]() -> int {
      const int rounds = router.ripupRounds();
      if (rounds <= 0 || router.softWires()) return 0;
      const size_t pinned0 = _routeorder.size();
      const int lo = router.minLayer(), top = router.topMetalLayer();
      // what two nets' shapes on a layer, metal or cut, must keep between them: the larger of the spacing the
      // router packs at and the one its own check asks for
      auto spaceOf = [&](const int z) {
        return std::max(std::max(router.baseSpaceX(z), router.baseSpaceY(z)),
                        std::max(router.drcSpaceX(z), router.drcSpaceY(z)));
      };
      // a net of the order file, of a symmetric pair or with nothing to route stays as it is
      auto movable = [&](const size_t i) {
        return i >= pinned0 && !nets[i]->excluded() && nets[i]->routable() && !nets[i]->isDetour()
            && !nets[i]->hopeless() && !symNets.count(nets[i]) && !selfSymOf.count(nets[i]);
      };
      auto othersOf = [&](const size_t i) -> Geom::LayerRects {     // all that net i keeps clear of for real
        Geom::LayerRects o;
        for (size_t k = 0; k < nets.size(); ++k) {
          if (k == i) continue;
          Geom::MergeLayerRects(o, nets[k]->pinSnapshotShapes());
          Geom::MergeLayerRects(o, nets[k]->routeShapes());
        }
        return o;
      };
      // The part of net k's route that leaves its pins: all of it within a pitch of a pin. A trial may cross k's
      // wire where k can go over or round it, but not there: with its escape gone k would have no route at all.
      auto pinEscapes = [&](const size_t k) -> Geom::LayerRects {
        Geom::LayerRects out;
        const Geom::LayerRects& wires = nets[k]->routeShapes();
        if (wires.empty()) return out;
        auto pitchOf = [&](const int z) {
          return (z >= lo && z <= top) ? std::max(router.baseWidthX(z), router.baseWidthY(z)) + spaceOf(z) : 0;
        };
        for (const auto& lp : nets[k]->pinSnapshotShapes()) {
          const int margin = std::max(pitchOf(lp.first), pitchOf(lp.first + 1));
          for (const auto& p : lp.second) {
            const Geom::Rect near = p.bloatby(margin);
            for (const auto& lw : wires)
              for (const auto& r : lw.second) {
                if (!near.overlaps(r)) continue;
                out[lw.first].emplace_back(std::max(r.xmin(), near.xmin()), std::max(r.ymin(), near.ymin()),
                                           std::min(r.xmax(), near.xmax()), std::min(r.ymax(), near.ymax()));
              }
          }
        }
        return out;
      };
      // whether net `own`'s shapes a come within a spacing of the shapes b on any layer
      auto crosses = [&](const Net* own, const Geom::LayerRects& a, const Geom::LayerRects& b) {
        for (const auto& la : a) {
          const auto itb = b.find(la.first);
          if (itb == b.end()) continue;
          const int sp = std::max(spaceOf(la.first), own->ndrSpace(la.first));
          for (const auto& ra : la.second) {
            const Geom::Rect grown = ra.bloatby(sp);
            for (const auto& rb : itb->second)
              if (grown.overlaps(rb, true)) return true;
          }
        }
        return false;
      };
      // routed again, a net is offered the tracks of the route it had (or of its trial): the grid the obstacles
      // give now need not hold them, and without them a path that is still clear can go unseen
      auto routeNet = [&](const size_t i, const Geom::LayerRects& keepClear, const Geom::LayerRects* tracks = nullptr,
                          const bool openOnly = false) {
        static const Geom::LayerRects none;
        std::set<int> xs, ys;
        if (tracks)
          for (const auto& l : *tracks)
            for (const auto& r : l.second) { xs.insert(r.xcenter()); ys.insert(r.ycenter()); }
        router.setNetName(nets[i]->name());
        applyDebug(router, i);
        if (!openOnly) nets[i]->clearRoutes();
        nets[i]->setGridLines(&xs, &ys);
        nets[i]->setQuick(true);
        if (openOnly) nets[i]->routeOpenOnly(router, keepClear, none, netObstacles(i), _uu, _bbox, _name);
        else nets[i]->route(router, keepClear, none, netObstacles(i), true, _uu, _bbox, _name);
        nets[i]->setQuick(false);
        nets[i]->setGridLines(nullptr, nullptr);
      };
      const size_t exp0 = router.moduleExpansions();
      // -reorderbudget bounds the rip-up of one attempt too (0: unbounded). A net-ordering pass costs a whole
      // route of the block and starts from nothing; the same expansions spent here start from the route there is.
      const size_t budget = router.reorderBudget() > 0 ? static_cast<size_t>(router.reorderBudget()) : 0;
      // one net's rip-up may use a share of it only: a net that takes many nets with it and still fails must not
      // leave the others, most of them closed for a fraction of that, without their turn
      size_t netExp0 = exp0, netBudget = 0;
      auto spent = [&]() {
        return budget > 0 && (router.moduleExpansions() - exp0 > budget
                              || (netBudget > 0 && router.moduleExpansions() - netExp0 > netBudget));
      };
      auto allSpent = [&]() { return budget > 0 && router.moduleExpansions() - exp0 > budget; };
      // every net is written down here before it is changed, so that a rip-up that does not pay is undone in full
      std::vector<std::pair<size_t, Net::RouteState>> journal;
      auto touch = [&](const size_t k) { journal.emplace_back(k, nets[k]->saveRoutes()); };
      auto rollback = [&](const size_t mark) {
        while (journal.size() > mark) {
          nets[journal.back().first]->restoreRoutes(journal.back().second);
          journal.pop_back();
        }
      };
      std::set<size_t> placed;                 // nets the rip-up under way has put down: the rest go around them
      std::set<const Net*> pinLimited;         // no path even through the other nets' wires
      // A crossed net loses only the connections in the way; once a round of that closes nothing, whole nets are
      // ripped up, since the wires left in place may be what blocks the rest.
      static const char* const wholeEnv = getenv("HANAN_RIP_WHOLE");      // 1: whole nets from the start, 0: never
      bool wholeNets = wholeEnv && std::atoi(wholeEnv) == 1;
      // Net i, open or ripped up, is routed as if the wires of the nets that may still move were not there; those it
      // crosses are ripped up and routed again around it, each by this same means if it must be, `depth` levels
      // down. Where one of them cannot be, net i is tried again going around that one. On false nothing is changed.
      std::function<bool(size_t, int)> close = [&](const size_t i, const int depth) -> bool {
        Net* v = nets[i];
        const std::string indent(2 * placed.size(), ' ');
        const size_t mark = journal.size();
        std::set<size_t> around;               // nets that could not be routed again with this one in their way
        bool keepEscapes = true;               // first with the other nets' ways out of their pins left alone
        for (int tries = 0; tries <= RIPUP_RETRIES && !spent(); ) {
          Geom::LayerRects hard;
          for (size_t k = 0; k < nets.size(); ++k) {
            if (k == i) continue;
            Geom::MergeLayerRects(hard, nets[k]->pinSnapshotShapes());
            if (!movable(k) || placed.count(k) || around.count(k)) Geom::MergeLayerRects(hard, nets[k]->routeShapes());
            else if (keepEscapes) Geom::MergeLayerRects(hard, pinEscapes(k));
          }
          touch(i);
          // only the connections it lacks: the wires it has were laid clear of everything and cross no one
          const Geom::LayerRects before = v->routeShapes();
          routeNet(i, hard, nullptr, true);
          if (v->unrouted()) {
            rollback(mark);
            if (keepEscapes && around.empty()) { keepEscapes = false; continue; }
            COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << ' ' << indent << "net=" << v->name()
                 << " : no path even through the other nets' wires\n";
            if (placed.empty() && around.empty()) pinLimited.insert(v);
            return false;
          }
          // The trial stays as this net's route: it kept clear of every pin and fixed wire as it was found, and
          // the nets it came within a spacing of are the ones ripped up now. (Routing it once more against what is
          // left can fail on a path that is clear: the grid then no longer holds the trial's tracks.)
          Geom::LayerRects added;
          for (const auto& l : v->routeShapes()) {
            const auto itb = before.find(l.first);
            for (const auto& r : l.second) {
              bool old = false;
              if (itb != before.end())
                for (const auto& b : itb->second) if (b.contains(r)) { old = true; break; }
              if (!old) added[l.first].push_back(r);
            }
          }
          std::vector<size_t> victims;
          std::string names;
          for (size_t k = 0; k < nets.size(); ++k) {
            if (k == i || !movable(k) || placed.count(k) || !crosses(v, added, nets[k]->routeShapes())) continue;
            victims.push_back(k);
            names += (names.empty() ? "" : ", ") + nets[k]->name();
          }
          COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << ' ' << indent << "net=" << v->name()
               << " : its path crosses " << victims.size() << " net(s)" << (names.empty() ? "" : " : " + names) << '\n';
          if (victims.empty()) return true;
          if (depth <= 0) { rollback(mark); return false; }
          std::vector<Geom::LayerRects> had;
          std::vector<char> wasOpen;
          std::map<size_t, size_t> kept;           // victim -> connections left in place
          for (const size_t k : victims) {
            touch(k);
            had.push_back(nets[k]->routeShapes());
            wasOpen.push_back(nets[k]->unrouted() ? 1 : 0);
            // only what is in the way, and what hangs on it: a supply or clock net has tens of connections
            if (wholeNets) nets[k]->clearRoutes();
            else {
              kept[k] = nets[k]->clearWires([&](const Geom::LayerRects& w) { return crosses(v, added, w); });
              COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << ' ' << indent << "net=" << nets[k]->name() << " : "
                   << kept[k] << " connection(s) left in place\n";
            }
          }
          placed.insert(i);
          size_t lost = nets.size();
          for (size_t vi = 0; vi < victims.size() && lost == nets.size(); ++vi) {
            const size_t k = victims[vi];
            routeNet(k, othersOf(k), &had[vi], kept[k] > 0);
            // a net that was open before is no loss if it stays open; one that was routed has to route again
            if (nets[k]->unrouted() && !wasOpen[vi] && !close(k, depth - 1)) lost = k;
          }
          placed.erase(i);
          if (lost == nets.size()) return true;
          rollback(mark);
          COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << ' ' << indent << "net=" << v->name() << " : "
               << nets[lost]->name() << " does not route with it in place; put back\n";
          around.insert(lost);
          ++tries;
        }
        return false;
      };
      const int openAtStart = countUnrouted();
      int roundsRun = 0;
      for (int round = 0; round < rounds && !allSpent(); ++round) {
        std::vector<size_t> open;
        for (size_t i = 0; i < nets.size(); ++i)
          if (movable(i) && nets[i]->unrouted() && !pinLimited.count(nets[i])) open.push_back(i);
        if (open.empty()) break;
        ++roundsRun;
        bool progress = false;
        for (const size_t i : open) {
          if (!nets[i]->unrouted()) continue;      // routed in passing, as a net another one crossed
          if (allSpent()) break;
          journal.clear();
          netExp0 = router.moduleExpansions();
          netBudget = budget / std::max<size_t>(4, open.size());
          if (!close(i, RIPUP_DEPTH)) continue;
          progress = true;
          std::set<size_t> moved;
          for (const auto& j : journal) if (j.first != i) moved.insert(j.first);
          COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << " net=" << nets[i]->name() << " : routed, and "
               << moved.size() << " net(s) routed again around it\n";
        }
        if (!progress) {
          if (wholeNets || wholeEnv) break;
          wholeNets = true;
        }
      }
      const int closed = openAtStart - countUnrouted();
      if (openAtStart > 0)
        COUT_AT(LogLevel::NET) << "RIPUP module=" << _name << " : closed " << closed << " of " << openAtStart
             << " open net(s) in " << roundsRun << " round(s), "
             << router.moduleExpansions() - exp0 << " expansions" << (allSpent() ? " (its budget)" : "") << '\n';
      return closed;
    };

    // one full routing attempt on the current 'nets' ordering: route once, and
    // if anything is open retry with adjacent-layer pin obstacles. Always starts
    // from a clean (snapshot-restored) state so attempts are independent.
    int attemptNo = 0;
    // What an attempt was routed under besides its net ordering: its number (the
    // attempt modes come on by number), whether the RSMT corridors were still on,
    // and the nets already retired. Routing an ordering again is the same routing
    // only with all three as they were.
    struct AttemptState {
      int no{0};
      bool rsmt{false};
      std::set<Net*> hopeless;
    };
    auto stateOfNext = [&]() -> AttemptState {
      AttemptState st;
      st.no = attemptNo + 1;
      st.rsmt = router.rsmtCorridor();
      for (auto& n : _nets) if (n.second.hopeless()) st.hopeless.insert(&n.second);
      return st;
    };
    // replay: route as that earlier attempt again, not as a new one
    auto attempt = [&](const AttemptState* replay = nullptr) -> int {
      if (replay) {
        router.setAttemptNo(replay->no);
        router.setRSMTCorridor(replay->rsmt);
        for (auto& n : _nets) n.second.setHopeless(replay->hopeless.count(&n.second) > 0);
      } else {
        router.setAttemptNo(++attemptNo);
      }
      // Open-net dumping (when enabled) must fire only on the LAST routing of this
      // attempt -- the adjacent-obstacle retry if it runs, else the base route --
      // so an open net gets exactly one debug LEF reflecting its final context.
      const bool wantDump = router.dumpOpenNets();
      router.setDumpOpenNets(false);
      for (auto& n : _nets) n.second.clearRoutes();
      // where the rip-up closed a net, the route it mended is kept and mended further by the passes that follow;
      // routing the block again with adjacent-layer pin obstacles is for a route it could do nothing with
      if (routeAllNets(false) && ripup() == 0 && countUnrouted() > 0) {
        COUT_AT(LogLevel::NET) << "module " << _name << " has unrouted nets; retrying with adjacent-layer pin obstacles\n";
        // with -ripup the mended base route is kept if the retry, mended too, does no better
        const bool mending = router.ripupRounds() > 0;
        const int baseOpen = countUnrouted();
        std::vector<std::pair<Net*, Net::RouteState>> baseRoutes;
        if (mending) for (auto& n : _nets) baseRoutes.emplace_back(&n.second, n.second.saveRoutes());
        for (auto& n : _nets) n.second.clearRoutes();
        router.setDumpOpenNets(wantDump);
        if (routeAllNets(true)) ripup();
        if (mending && countUnrouted() >= baseOpen) {
          COUT_AT(LogLevel::NET) << "module " << _name << " : the retry leaves " << countUnrouted() << " net(s) open against "
               << baseOpen << "; keeping the first route\n";
          for (auto& b : baseRoutes) b.first->restoreRoutes(b.second);
        }
      }
      router.setDumpOpenNets(wantDump);
      // A net that has not laid a single wire in this many whole attempts is not
      // going to on the next one either; the reorder loop spends most of its
      // searches on exactly these, and every one of them fails. Retire it.
      // Two signals have to agree before a net is retired: the pre-route escape
      // check flagged one of its pins as having no guaranteed escape, and the
      // router has since confirmed it by routing nothing for N whole attempts.
      // Either alone is wrong often enough to cost nets -- barren-only retires
      // nets that route on attempt four, flagged-only has 44% precision here.
      if (router.hopelessAfter() > 0 && !replay) {
        for (auto& n : _nets) {
          Net& v = n.second;
          if (v.excluded() || !v.routable() || v.hopeless()) continue;
          v.noteAttempt(!v.unrouted() || !v.routeShapes().empty());
          if (v.barrenAttempts() >= router.hopelessAfter() && satBlocked.count(&v)) {
            v.setHopeless(true);
            COUT_AT(LogLevel::NET) << "module " << _name << " : net " << v.name() << " routed nothing in "
                 << v.barrenAttempts() << " attempt(s); not retrying it\n";
          }
        }
      }
      return countUnrouted();
    };

    // Open-net debug dumping is deferred to a single final attempt (below), so an
    // intermediate reorder ordering that leaves a net open -- but a later ordering
    // routes -- does not write a stale debug LEF. Suppress it during the search.
    const bool dumpOpen = router.dumpOpenNets();
    const bool rsmtOn = router.rsmtCorridor();
    router.setDumpOpenNets(false);

    router.resetModuleExpansions();
    AttemptState bestState = stateOfNext();   // the attempt the best result came from
    AttemptState liveState = bestState;       // the attempt the live routes came from
    const long long baseStartNs = Router::Router::nowNs();
    int bestUnrouted = attempt();
    const long long baseNs = Router::Router::nowNs() - baseStartNs;   // what one more pass costs
    const size_t baseExpansions = router.moduleExpansions();

    // If nets remain open, the net ordering is usually to blame: a net routed
    // early lays wire across a resource a later net needs, leaving it blocked.
    // Iterate (rip-up and reorder), each pass giving the nets that were left open
    // a higher priority so they route earlier, and keep the order that leaves the
    // fewest nets open.
    const int passes = router.effectiveReorderPasses(baseExpansions);
    if (passes < router.reorderPasses()) {
      COUT_AT(LogLevel::NET) << "module " << _name << " : base route took " << baseExpansions
           << " expansions; capping reorder at " << passes << " pass(es) instead of "
           << router.reorderPasses() << '\n';
    }
    const size_t pinned = _routeorder.size();
    if (bestUnrouted > 0 && passes > 0 && (pinned > 0 || nets.size() > 1)) {
      COUT_AT(LogLevel::NET) << "module " << _name << " has " << bestUnrouted
           << " unrouted net(s); promoting blocked nets up the routing order (up to "
           << passes << " pass(es))\n";
      NetsVec bestOrder = nets;
      std::unordered_map<const Net*, int> blockCount;   // times a net was left open
      std::unordered_map<const Net*, int> baseIdx;      // original tail position (tie-break)
      for (size_t i = pinned; i < nets.size(); ++i) baseIdx[nets[i]] = static_cast<int>(i);

      // Symmetric pairs, then self-symmetric nets, then the rest: kept while promoting an open net changes the
      // order. Where it puts the net back behind the pairs, the promotion is lost, and so would every random
      // order's be: the grouping is given up, only each pair's own order stays (a strongarm comparator's
      // self-symmetric clock stayed open behind five pairs that had closed the way to its pins).
      auto normalize = [&](NetsVec o) -> NetsVec {
        enforceAvoidOrder(o);
        if (!_sympairs.empty() || !_selfsyms.empty()) enforceSymOrder(o);
        return o;
      };
      // nets the live routes left open, those of the routing_order too: their place is fixed, but a later attempt
      // routes with other modes (same-net tracing, boundary escapes) that may be all they need
      auto openAll = [&]() -> NetsVec {
        NetsVec o;
        for (Net* v : nets) {
          if (!v->excluded() && v->routable() && v->unrouted()) o.push_back(v);
        }
        return o;
      };

      typedef std::pair<int, NetsVec> OrderKey;   // (attempt mode, ordering)
      auto keyFor = [&](const NetsVec& o) -> OrderKey {
        // the attempt this ordering would be routed as is the next one
        return OrderKey(Router::Router::attemptMode(attemptNo + 1), o);
      };
      std::map<OrderKey, NetsVec> tried;          // (mode, ordering) -> nets it left open
      NetsVec openNets = openAll();              // open nets of the latest ordering
      tried[OrderKey(Router::Router::attemptMode(attemptNo), nets)] = openNets;

      std::mt19937 rng(0);
      bool randomOrder = false;
      // Consecutive passes that failed to beat the best. Each pass costs a full
      // re-route of the block, so once the orderings stop helping there is
      // nothing to buy by running more of them.
      int stale = 0;
      const int maxIters = passes * 8;
      const int maxShuffles = 64;
      int pass = 0;
      for (int iter = 0; pass < passes && iter < maxIters && bestUnrouted > 0; ++iter) {
        if (pass == Router::Router::RSMT_RELAX_AFTER_PASS && router.rsmtCorridor()) {
          COUT_AT(LogLevel::NET) << "module " << _name << " : relaxing RSMT corridors after "
               << pass << " reorder pass(es)\n";
          router.setRSMTCorridor(false);
        }
        if (openNets.empty()) break;
        // -deadline: a pass is started only if it and a re-route of the best ordering
        // (each about as long as the base route) still fit, so none is cut short
        if (router.deadlineNs() > 0 && Router::Router::nowNs() + 2 * baseNs + baseNs / 2 > router.deadlineNs()) {
          COUT << "module " << _name << " : no time for another reorder pass before the deadline; stopping at "
               << pass << '\n';
          break;
        }
        for (Net* v : openNets) ++blockCount[v];

        if (!randomOrder) {
          NetsVec promoted = nets;
          std::stable_sort(promoted.begin() + pinned, promoted.end(),
            [&](const Net* a, const Net* b) {
              const int ba = blockCount[a], bb = blockCount[b];
              if (ba != bb) return ba > bb;
              return baseIdx[a] < baseIdx[b];
            });
          NetsVec newOrder = normalize(promoted);
          if (newOrder == nets && symGrouped) {
            symGrouped = false;
            COUT_AT(LogLevel::NET) << "module " << _name << " : the symmetric nets' place in the order holds the"
                 " open net(s) back; promoting them ahead of it\n";
            newOrder = normalize(std::move(promoted));
          }
          if (newOrder == nets) {
            randomOrder = true;
            COUT_AT(LogLevel::NET) << "module " << _name << " : promotion converged after " << pass
                 << " pass(es); trying random net orderings (seed 0) for the rest\n";
          } else {
            nets = std::move(newOrder);
            auto it = tried.find(keyFor(nets));
            if (it != tried.end()) {
              openNets = it->second;
              continue;
            }
          }
        }
        if (randomOrder) {
          NetsVec cand;
          bool found = false;
          for (int t = 0; t < maxShuffles && !found; ++t) {
            cand = nets;
            std::shuffle(cand.begin() + pinned, cand.end(), rng);
            cand = normalize(std::move(cand));
            found = (tried.find(keyFor(cand)) == tried.end());
          }
          if (!found && pinned > 0) {
            // every order the routing_order leaves has been routed in this mode: go on to the attempt that starts
            // the next one, with the order as it is
            const int mode = Router::Router::attemptMode(attemptNo + 1);
            int n = attemptNo + 1;
            while (n <= Router::Router::LAST_MODE_FROM_ATTEMPT && Router::Router::attemptMode(n) == mode) ++n;
            if (n <= Router::Router::LAST_MODE_FROM_ATTEMPT) {
              attemptNo = n - 1;
              cand = nets;
              found = (tried.find(keyFor(cand)) == tried.end());
            }
          }
          if (!found) break;      // nothing left that has not already been routed
          nets = std::move(cand);
        }

        const OrderKey key = keyFor(nets);
        liveState = stateOfNext();
        const int u = attempt();
        openNets = openAll();
        tried[key] = openNets;
        ++pass;
        COUT_AT(LogLevel::NET) << "  reorder pass " << pass << "/" << passes << " : "
             << u << " unrouted (best so far " << std::min(u, bestUnrouted) << ")\n";
        if (u < bestUnrouted) { bestUnrouted = u; bestOrder = nets; bestState = liveState; stale = 0; }
        else if (++stale >= Router::Router::REORDER_STALE_LIMIT) {
          COUT_AT(LogLevel::NET) << "module " << _name << " : no improvement in "
               << stale << " pass(es); stopping at " << pass << "/" << passes << '\n';
          break;
        }
      }
      // The live routes are the best ones only if they came from the best attempt
      // itself: the same ordering routed under a later attempt's modes is another
      // routing (a public 72-transistor block: the best ordering left 6 nets open
      // as attempt 2 and 8 when it was routed again as attempt 4).
      const bool reroute = (liveState.no != bestState.no);
      nets = bestOrder;
      if (reroute) {
        COUT_AT(LogLevel::NET) << "module " << _name << " : re-routing with best ordering ("
             << bestUnrouted << " unrouted)\n";
        // the time for it was kept back from the passes: it is not cut by -deadline
        const long long deadline = router.deadlineNs();
        router.setDeadlineNs(0);
        attempt(&bestState);
        router.setDeadlineNs(deadline);
        liveState = bestState;
      }
    }

    // Final-pass diagnostics: if any net is still open, reproduce the final
    // ordering once more with open-net dumping on, so only nets open in the FINAL
    // result get a debug LEF (pins/srcs/tgts/obstacles). 'nets' already holds the
    // best (final) ordering, and the attempt is replayed as the one it came from,
    // so this attempt is deterministic and identical.
    if (dumpOpen && countUnrouted() > 0 && !router.pastDeadline()) {
      router.setDumpOpenNets(true);
      attempt(&bestState);
      router.setDumpOpenNets(false);
    }
    router.setRSMTCorridor(rsmtOn);     // restore for sibling hierarchies
    router.setDumpOpenNets(dumpOpen);   // restore for sibling hierarchies

    router.clearObstacles();
    std::set<std::string> _addednets;
    for (auto& p : _pins) {
      auto itn = _nets.find(p.first);
      //COUT << "DEBUG pin name " << p.first << '\n';
      if (itn != _nets.end()) {
        _addednets.insert(itn->first);
        //COUT << "DEBUG found net : " << itn->second.name() << ' ' << itn->second.routeShapesWithPins().size() << '\n';
        if (!itn->second.excluded()) p.second->copyRects(itn->second.routeShapesWithPins());
        else {
          COUT_AT(LogLevel::NET) << "excluded : " << itn->second.name() << "\n";
          for (auto& pin : itn->second.pins()) {
            COUT_AT(LogLevel::NET) << "pin : " << pin->name() << '\n';
            // copyRects appends a port, and the module's own boundary pin is a
            // member of its net -- so pin can be p.second and the append would
            // reallocate the vector being iterated. Walk a snapshot instead.
            const Ports ports = pin->ports();
            for (auto& port : ports) {
              COUT_AT(LogLevel::NET) << "port : " << port->name() << '\n';
              p.second->copyRects(port->shapes(), true);
            }
          }
        }
      }
    }
    for (auto& n : _nets) {
      if (_addednets.find(n.first) == _addednets.end()) {
        //COUT << "unadded net : " << n.first << '\n';
        Geom::MergeLayerRects(_internalroutes, n.second.routeShapesWithPins());
      }
    }
    {
      Geom::LayerRects laid;
      for (auto& n : _nets)
        if (!n.second.excluded()) Geom::MergeLayerRects(laid, n.second.routeShapesWithPins());
      { TIME_MA(&checkTime); escapeCheck("post-route", &laid, true); }
    if (router.abutEscape() && router.abutSeen() > 0) {
      COUT_AT(LogLevel::NET) << "ABUT " << _name << " : " << router.abutSeen()
           << " pad check(s) against a shape already touching the pin, "
           << router.abutAllowed() << " allowed through on overlap\n";
    }
    }
    { TIME_MA(&writeTime); writeDEF(outdir); }
  }
  { TIME_MA(&checkTime); checkDRC(router); }
  if (!_leaf) {
    TIME_MA(&writeTime);
    writeLEF(outdir);
  }
  _routed = 1;   // shorts are checked once, on the final routes (main)
}

void Module::checkShort() const
{
  COUT_AT(LogLevel::NET) << "Checking SHORTS for module : " << _name << '\n';
  using namespace boost::polygon::operators;
  std::map<int, std::map<const Net*, PolySet>> byLayer;
  for (auto& n : _nets) {
    if (n.second.excluded()) continue;
    for (auto& l : n.second.routeShapesWithPins()) {
      auto& ps = byLayer[l.first][&n.second];
      for (auto& r : l.second) ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
    }
  }

  int shorts = 0;
  // net vs net
  for (auto& lv : byLayer) {
    const int z = lv.first;
    std::vector<std::pair<const Net*, const PolySet*>> v;
    v.reserve(lv.second.size());
    for (auto& kv : lv.second) v.emplace_back(kv.first, &kv.second);
    for (size_t i = 0; i < v.size(); ++i) {
      for (size_t j = i + 1; j < v.size(); ++j) {
        PolySet x(*v[i].second);
        x &= *v[j].second;
        PRects rs;
        get_rectangles(rs, x);
        for (const auto& r : rs) {
          const Geom::Rect o(bp::xl(r), bp::yl(r), bp::xh(r), bp::yh(r));
          COUT << "SHORT (router or pin) between " << v[i].first->name() << " & "
               << v[j].first->name() << " @ layer : " << z << '\n';
          COUT << o.str() << '\n';
          ++shorts;
        }
      }
    }
  }

  // net vs obstacle. A net's own metal is what is continuous with its PINS: traced from its wires as well,
  // every obstacle a wire crosses would count as the net's own and no short could show. An obstacle over
  // another net's pin is never the net's own, and does not carry the trace.
  auto insertAll = [](PolySet& ps, const Geom::Rects& rs) {
    for (const auto& r : rs) ps.insert(PRect(r.xmin(), r.ymin(), r.xmax(), r.ymax()));
  };
  for (auto& lv : byLayer) {
    const int z = lv.first;
    auto oit = _obstacles.find(z);
    if (oit == _obstacles.end() || oit->second.empty()) continue;
    const Geom::Rects& obs = oit->second;
    std::map<const Net*, Geom::Rects> pinRects;
    for (auto& n : _nets) {
      // as they were before routing, which adds a net's wires to its pins' ports; a net never routed has no snapshot
      Geom::LayerRects shapes = n.second.pinSnapshotShapes();
      if (shapes.empty())
        for (auto& pin : n.second.pins())
          for (auto& port : pin->ports()) Geom::MergeLayerRects(shapes, port->shapes());
      auto it = shapes.find(z);
      if (it != shapes.end()) pinRects[&n.second] = it->second;
    }
    // the nets whose pins each obstacle covers, at least in part; built once a wire is found on an obstacle
    std::vector<std::set<const Net*>> over;
    auto interiorsMeet = [](const Geom::Rect& a, const Geom::Rect& b) {
      return a.xmin() < b.xmax() && b.xmin() < a.xmax() && a.ymin() < b.ymax() && b.ymin() < a.ymax();
    };
    for (auto& kv : lv.second) {
      const Net* n = kv.first;
      const Geom::Rects& own = pinRects[n];
      PolySet pins, wires(kv.second);
      insertAll(pins, own);
      wires -= pins;
      PRects wrects;
      get_rectangles(wrects, wires);
      if (wrects.empty()) continue;
      Geom::Rects wr;
      Geom::Rect wbox;
      for (const auto& w : wrects) {
        wr.emplace_back(bp::xl(w), bp::yl(w), bp::xh(w), bp::yh(w));
        wbox.merge(wr.back());
      }
      std::vector<size_t> hit;
      for (size_t i = 0; i < obs.size(); ++i) {
        if (!interiorsMeet(wbox, obs[i])) continue;
        for (const auto& w : wr)
          if (interiorsMeet(w, obs[i])) { hit.push_back(i); break; }
      }
      if (hit.empty()) continue;
      if (over.empty()) {
        over.resize(obs.size());
        for (const auto& pr : pinRects)
          for (const auto& p : pr.second)
            for (size_t i = 0; i < obs.size(); ++i)
              if (interiorsMeet(p, obs[i])) over[i].insert(pr.first);
      }
      auto foreign = [&](size_t i) { return over[i].size() > (over[i].count(n) ? 1u : 0u); };
      PolySet carrier(pins);
      for (size_t i = 0; i < obs.size(); ++i)
        if (!foreign(i)) carrier.insert(PRect(obs[i].xmin(), obs[i].ymin(), obs[i].xmax(), obs[i].ymax()));
      PPolys polys;
      carrier.get(polys);
      PolySet ownMetal(pins);
      for (const auto& poly : polys) {
        PolySet touch;
        touch.insert(poly);
        touch &= pins;
        if (!touch.empty()) ownMetal.insert(poly);
      }
      // by what the obstacle covers, so that overlapping rectangles of one kind make one report
      std::map<std::set<std::string>, PolySet> found;
      for (size_t i : hit) {
        std::set<std::string> names;
        if (foreign(i)) for (const Net* o : over[i]) names.insert(o->name());
        found[names].insert(PRect(obs[i].xmin(), obs[i].ymin(), obs[i].xmax(), obs[i].ymax()));
      }
      for (auto& f : found) {
        f.second &= wires;
        f.second -= ownMetal;
        PRects rs;
        get_rectangles(rs, f.second);
        for (const auto& r : rs) {
          const Geom::Rect o(bp::xl(r), bp::yl(r), bp::xh(r), bp::yh(r));
          COUT << "SHORT between " << n->name() << " & obstacle @ layer : " << z;
          if (!f.first.empty()) {
            COUT << " (the obstacle covers pins of";
            for (const auto& name : f.first) COUT << ' ' << name;
            COUT << (f.first.count(n->name()) ? " : a bounding box in the LEF? check against the cell's layout)" : ")");
          }
          COUT << '\n' << o.str() << '\n';
          ++shorts;
        }
      }
    }
  }
  if (shorts) COUT << "SHORT_SUMMARY module " << _name << " : " << shorts << " short(s)\n";
}

int Module::checkDRC(const Router::Router& router) const
{
  if (_leaf) return 0;
  // route() is re-entered for a module already routed as someone's child, so this
  // can run more than once: start from a clean slate rather than accumulating.
  _drcmarkers.clear();
  _drccount = 0;
  _drcplacement = 0;
  struct Shape {
    Geom::Rect r;
    const void* owner;   // net identity; shapes of one net never conflict
    bool routed;
  };
  std::map<int, std::vector<Shape>> byLayer;
  for (auto& n : _nets) {
    if (n.second.excluded()) continue;
    const void* id = &n.second;
    for (auto& l : n.second.routeShapes())
      for (auto& r : l.second) byLayer[l.first].push_back({r, id, true});
    // A net's own pins are input geometry, but carry its identity so that a
    // route landing on the pin it is connecting to is never reported.
    for (auto& pin : n.second.pins())
      for (auto& p : pin->ports())
        for (auto& l : p->shapes())
          for (auto& r : l.second) byLayer[l.first].push_back({r, id, false});
  }
  // Only pairs with a routed side are ever reported, so input geometry that is
  // nowhere near a route can neither raise a violation nor bridge one polygon to
  // another that we would compare. Bound each layer by the routed extent, grown
  // by the spacing, and drop everything outside -- without this the union and the
  // pair scan both run over every obstacle in the module and become the dominant
  // cost on a large hierarchy.
  std::map<int, Geom::Rect> routedBox;
  for (auto& lv : byLayer) {
    Geom::Rect b;
    for (auto& s : lv.second) if (s.routed) b.merge(s.r);
    if (b.valid()) {
      const int pad = std::max(router.drcSpaceX(lv.first), router.drcSpaceY(lv.first)) + 1;
      routedBox[lv.first] = b.bloatby(pad, pad);
    }
  }
  auto nearRoutes = [&](int l, const Geom::Rect& r) {
    auto it = routedBox.find(l);
    return it != routedBox.end() && it->second.overlaps(r);
  };
  for (auto& l : _obstacles)
    for (auto& r : l.second)
      if (nearRoutes(l.first, r)) byLayer[l.first].push_back({r, nullptr, false});

  // Rectangles that touch or overlap are one piece of metal, so spacing between
  // them is meaningless -- a wire and the via pad it lands on, or a pin and the
  // route that connects to it, are a single polygon however many rects describe
  // it. Merge per layer with boost::polygon first and only ever measure across
  // merged polygons; comparing raw rectangles fires on two halves of one shape.
  //
  // Per routed polygon P: anything that lies within the spacing of P but is not
  // part of P is a violation. Grow P by the spacing, intersect with all the metal
  // on the layer, and subtract P itself -- what survives is exactly the intruding
  // metal, and it doubles as the marker geometry.
  using namespace boost::polygon::operators;
  int count = 0, placementCount = 0;
  std::set<std::tuple<int, int, int, int, int>> seen;
  for (auto& lv : byLayer) {
    const int z = lv.first;
    if (z < router.minLayer() || z > router.maxLayer()) continue;
    const int sx = router.drcSpaceX(z), sy = router.drcSpaceY(z);
    if (sx <= 0 && sy <= 0) continue;
    // Merge each net's own metal (its routes plus the pins they land on) into
    // polygons. Merging is deliberately per net: the obstacle set is a bag of
    // unrelated metal from many cells, so unioning everything chains a route to
    // half the layer through shapes it has nothing to do with and hides real
    // violations.
    std::map<const void*, PolySet> byOwner;
    std::set<const void*> routedOwners;
    for (const auto& s : lv.second) {
      byOwner[s.owner].insert(PRect(s.r.xmin(), s.r.ymin(), s.r.xmax(), s.r.ymax()));
      if (s.routed) routedOwners.insert(s.owner);
    }
    for (const void* id : routedOwners) {
      PolySet pinps;
      for (const auto& sh : lv.second)
        if (sh.owner == id && !sh.routed)
          pinps.insert(PRect(sh.r.xmin(), sh.r.ymin(), sh.r.xmax(), sh.r.ymax()));
      PRects pinr;
      get_max_rectangles(pinr, pinps);
      auto preExisting = [&](const Geom::Rect& bb) {
        for (const auto& pr : pinr) {
          const Geom::Rect q(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr));
          if (q.overlaps(bb)) return false;
          const int qdx = std::max(0, std::max(bb.xmin() - q.xmax(), q.xmin() - bb.xmax()));
          const int qdy = std::max(0, std::max(bb.ymin() - q.ymax(), q.ymin() - bb.ymax()));
          if (qdx == 0 && qdy == 0) continue;
          if (qdx < sx && qdy < sy) return true;
        }
        return false;
      };
      PRects selfr;
      get_max_rectangles(selfr, byOwner[id]);   // this net as merged polygons
      for (const auto& s : lv.second) {
        if (s.owner == id) continue;            // same net: never a spacing check
        const Geom::Rect& b = s.r;
        bool touching = false;
        for (const auto& pr : selfr) {
          const Geom::Rect a(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr));
          if (a.overlaps(b)) { touching = true; break; }   // one polygon, or a short
        }
        if (touching) continue;
        for (const auto& pr : selfr) {
          const Geom::Rect a(bp::xl(pr), bp::yl(pr), bp::xh(pr), bp::yh(pr));
          const int dx = std::max(0, std::max(b.xmin() - a.xmax(), a.xmin() - b.xmax()));
          const int dy = std::max(0, std::max(b.ymin() - a.ymax(), a.ymin() - b.ymax()));
          if (dx == 0 && dy == 0) continue;               // overlap: checkShort's job
          if (dx >= sx || dy >= sy) continue;             // clear on at least one axis
          Geom::Rect m(a);
          m.merge(b);
          if (!seen.emplace(z, m.xmin(), m.ymin(), m.xmax(), m.ymax()).second) continue;
          const bool placement = !s.routed && preExisting(b);
          COUT << "DRC spacing " << (placement ? "(placement) " : "(router) ")
               << _name << " layer " << layerName(z) << " : "
               << a.str() << " vs " << b.str()
               << " dx=" << dx << " dy=" << dy << " need " << sx << 'x' << sy << '\n';
          _drcmarkers[z].push_back(m);
          if (placement) ++placementCount; else ++count;
        }
      }
    }
  }
  if (count || placementCount)
    COUT << "DRC module " << _name << " : " << count << " router-caused, "
         << placementCount << " placement spacing violation(s)\n";
  _drccount = count;
  _drcplacement = placementCount;
  return count;
}

void Module::writeDEF(const std::string& outdir, const std::string& nstr, const std::string& netname) const
{
  std::ofstream ofs(outdir + _name + nstr + ".def");
  if (ofs.is_open()) {
    ofs << "VERSION 5.8 ;\nDIVIDERCHAR \"/\" ;\nBUSBITCHARS \"[]\" ;\nDESIGN " << _name << " ;\n";
    ofs << "UNITS DISTANCE MICRONS " << _uu << " ;\n";
    ofs << "DIEAREA ( " << _bbox.xmin() << ' ' << _bbox.ymin() << " ) ( " << _bbox.xmax() << ' ' << _bbox.ymax() << " ) ; \n\n";
    if (!_instances.empty() || !netname.empty()) {
      ofs << "COMPONENTS " << (_instances.size() + !netname.empty()) << " ;\n";
      for (auto& inst : _instances) {
        auto& tr = inst->transform();
        ofs << "- " << inst->name() << ' ' << inst->moduleName();
        ofs << " + PLACED ( ";
        ofs << ((tr.sX() > 0 ) ? tr.x() : (tr.x() - inst->bbox().width()))  << ' ';
        ofs << ((tr.sY() > 0 ) ? tr.y() : (tr.y() - inst->bbox().height())) << " ) " << tr.orient() << " ;\n";
      }
      if (!netname.empty()) {
        ofs << "- " << _name << '_' << netname << "_0 " << _name << '_' << netname;
        ofs << " + PLACED ( 0 0 ) N ;\n";
      }
      ofs << "END COMPONENTS\n\n";
    }
    if (!_nets.empty()) {
      unsigned corridorNets = 0;
      for (auto& n : _nets) if (!n.second.corridor().empty()) ++corridorNets;
      ofs << "NETS " << (_nets.size() + corridorNets) << " ;\n ";
      for (auto& n : _nets) {
        ofs << "- " << n.first << "\n";
        // Emit the pins in a stable, name-sorted order. Net::pins() is a
        // std::set keyed by Pin pointer, whose address ordering varies between
        // runs (ASLR), so iterating it directly makes the DEF non-deterministic.
        std::vector<const Pin*> orderedPins(n.second.pins().begin(), n.second.pins().end());
        std::sort(orderedPins.begin(), orderedPins.end(),
            [](const Pin* a, const Pin* b) { return a->name() < b->name(); });
        for (auto& p : orderedPins) {
          std::string instname = p->name();
          std::string pinname  = p->name();
          auto ppos = p->name().rfind(SEPARATOR);
          if (ppos != std::string::npos) {
            instname = p->name().substr(0, ppos);
            pinname  = p->name().substr(ppos + SEPARATOR.size());
          }
          ofs << " ( " << instname << ' ' << pinname << " )";
        }
        auto& routeShapes = n.second.routeShapes();
        if (!routeShapes.empty()) {
          ofs << "\n";
          for (auto& l : routeShapes) {
            for (auto& r : l.second) {
              ofs << "  + RECT " << layerName(l.first);
              ofs << " ( " << r.xmin() << ' ' << r.ymin() << " ) ( " << r.xmax() << ' ' << r.ymax() << " )\n";
            }
          }
        } else {
          ofs << "\n";
          for (auto& pin : orderedPins) {
            for (auto& p : pin->ports()) {
              const auto& shapes = p->shapes();
              if (!shapes.empty()) {
                for (auto& l : shapes) {
                  if (layerName(l.first)[0] == 'M') {
                    ofs << "  + RECT " << layerName(l.first);
                    for (auto& r : l.second) {
                      ofs << " ( " << r.xmin() << ' ' << r.ymin() << " ) ( " << r.xmax() << ' ' << r.ymax() << " )\n";
                      break;
                    }
                    break;
                  }
                }
              }
            }
          }
        }
        ofs << " ;\n";
      }
      for (auto& n : _nets) {
        if (n.second.corridor().empty()) continue;
        ofs << "- " << n.first << "_RSMT_CORRIDOR\n";
        for (auto& r : n.second.corridor()) {
          ofs << "  + RECT RSMT_CORRIDOR ( " << r.xmin() << ' ' << r.ymin()
              << " ) ( " << r.xmax() << ' ' << r.ymax() << " )\n";
        }
        ofs << " ;\n";
      }
      ofs << "END NETS\n\n";
    }
    /*if (!_internalroutes.empty()) {
      ofs << "FILLS " << _internalroutes.size() << " ;\n ";
      for (auto& l : _internalroutes) {
        ofs << "  - LAYER " << layerName(l.first) << "\n";
        for (unsigned i = 0; i < l.second.size(); ++i) {
          auto& r = l.second[i];
          ofs << "    RECT ( " << r.xmin() << ' ' << r.ymin() << " ) ( " << r.xmax() << ' ' << r.ymax() << " )";
          if (i == l.second.size() - 1) ofs << " ;\n";
          else ofs << "\n";
        }
      }
      ofs << "END FILLS\n\n";
    }*/
    ofs << "END DESIGN\n";
  }
}

void Module::writeLEF(const std::string& outdir) const
{
  std::ofstream ofs(outdir + _name + "_interim_hier.lef");
  if (ofs.is_open()) {
    ofs << "MACRO " << _name << "\n";
    ofs << "  UNITS\n    DISTANCE MICRONS " << _uu << ";\n  END UNITS\n";
    ofs << "  ORIGIN "  << _bbox.xmin()  << ' ' << _bbox.ymin() << " ;\n";
    ofs << "  FOREIGN " << _name << ' '  << (1.*_bbox.xmin()/_uu) << ' ' << (1.*_bbox.ymin()/_uu) << " ;\n";
    ofs << "  SIZE "    << (1.*_bbox.width()/_uu) << " BY " << (1.* _bbox.height()/_uu) << " ;\n";
    if (!_pins.empty()) {
      for (auto& pin : _pins) {
        ofs << "  PIN " << pin.first << "\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n";
        for (auto& p : pin.second->ports()) {
          const auto& shapes = p->shapes();
          if (!shapes.empty()) {
            ofs << "    PORT\n";
            for (auto& l : shapes) {
              ofs << "      LAYER " << layerName(l.first) << " ;\n";
              for (auto& r : l.second) {
                ofs << "        RECT " << (r.xmin()*1.0/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
              }
            }
            ofs << "    END\n";
          }
        }
        ofs << "  END " << pin.first << '\n';
      }
    }
    if (!_obstacles.empty() || !_internalroutes.empty()) {
      ofs << "    OBS\n";
      for (auto& l : _obstacles) {
        ofs << "      LAYER " << layerName(l.first) << " ;\n";
        for (auto& r : l.second) {
          ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
        }
      }
      for (auto& l : _internalroutes) {
        ofs << "      LAYER " << layerName(l.first) << " ;\n";
        for (auto& r : l.second) {
          ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
        }
      }
      for (auto& n : _nets) {
        if (n.second.excluded()) continue;
        for (auto& l : n.second.routeShapes()) {
          if (l.second.empty()) continue;
          ofs << "      LAYER SOL_" << layerName(l.first) << '_' << n.first << " ;\n";
          for (auto& r : l.second) {
            ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' '
                << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
          }
        }
      }
      for (auto& n : _nets) {
        if (n.second.corridorEdges().empty()) continue;
        ofs << "      LAYER RSMT_" << n.first << " ;\n";
        for (auto& r : n.second.corridorEdges()) {
          ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' '
              << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
        }
      }
      for (auto& l : _drcmarkers) {
        ofs << "      LAYER DRC_" << layerName(l.first) << " ;\n";
        for (auto& r : l.second) {
          ofs << "        RECT " << (1.*r.xmin()/_uu) << ' ' << (1.*r.ymin()/_uu) << ' ' << (1.*r.xmax()/_uu) << ' ' << (1.*r.ymax()/_uu) << " ;\n";
        }
      }
      ofs << "    END\n";
    }
    ofs << "END " << _name << "\n";
  }
}

}
