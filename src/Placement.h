#ifndef PLACEMENT_H_
#define PLACEMENT_H_
#include <functional>
#include <fstream>
#include "Geom.h"
#include "Layer.h"
#include "Router.h"

namespace Placement {

class Module;
class Netlist;
class Instance;
typedef std::vector<Instance*> Instances;
typedef std::map<std::string, Module*> Modules;

class Port {
  private:
    std::string _name;
    Geom::LayerRects _shapes;
    Geom::Rect _bbox;
    unsigned int _virtual : 1;
  public:
    Port(const std::string& name = "", const bool virt = false) : _name{name}, _bbox{}, _virtual{static_cast<unsigned>(virt ? 1 : 0)} {}
    const std::string& name() const { return _name; }
    void setName(const std::string& name) { _name = name; }
    void addRect(const int layer, const Geom::Rect& r);
    const Geom::LayerRects& shapes() const { return _shapes; }
    const Geom::Rect& bbox() const { return _bbox; }
    void copyRects(const Geom::LayerRects& lr)
    {
      Geom::MergeLayerRects(_shapes, lr, &_bbox);
    }
    void setShapes(const Geom::LayerRects& s)
    {
      _shapes = s;
      _bbox = Geom::Rect();
      for (const auto& l : _shapes) for (const auto& r : l.second) _bbox.merge(r);
    }
    Port* getTransformedPort(const Geom::Transform& tr) const;
    void print() const;
    bool isVirtualPort() const { return _virtual ? true : false; }
};
typedef std::vector<Port*> Ports;
typedef std::vector<const Port*> PortCVec;
typedef std::pair<const Port*, const Port*> PortPair;
typedef std::vector<PortPair> PortPairs;

class Pin {
  private:
    std::string _name;
    Ports _ports;
    Geom::Rect _bbox;
    unsigned int _virtual : 1;
  public:
    Pin(const std::string& name = "", const bool virt = false) : _name{name}, _bbox{}, _virtual{static_cast<unsigned>(virt ? 1 : 0)} {}
    const std::string& name() const { return _name; }
    bool isVirtualPin() const { return _virtual ? true : false; }
    void print() const;
    void addPort(Port* p) 
    {
      if (p != nullptr)  {
        p->setName(_name + "_port_" + std::to_string(_ports.size()));
        _ports.push_back(p);
        _bbox.merge(p->bbox());
      }
    }
    void clearPorts() { for (auto& p : _ports) delete p; _ports.clear(); }
    ~Pin() { clearPorts(); }
    const Ports& ports() const { return _ports; }
    // Routing only ever appends to a pin (a new port, or more rects on the last
    // one), so a snapshot of the port shapes is enough to undo a whole route.
    std::vector<Geom::LayerRects> snapshotPorts() const
    {
      std::vector<Geom::LayerRects> s;
      s.reserve(_ports.size());
      for (auto& p : _ports) s.push_back(p->shapes());
      return s;
    }
    void restorePorts(const std::vector<Geom::LayerRects>& s)
    {
      while (_ports.size() > s.size()) { delete _ports.back(); _ports.pop_back(); }
      _bbox = Geom::Rect();
      for (size_t i = 0; i < _ports.size(); ++i) {
        _ports[i]->setShapes(s[i]);
        _bbox.merge(_ports[i]->bbox());
      }
    }
    void copyRects(const Geom::LayerRects& lr, bool newport = false)
    {
      if (_ports.empty() || newport) {
        addPort(new Port("", isVirtualPin()));
      }
      _ports.back()->copyRects(lr);
    }
};
// A net's pins in name order (the address only breaks ties): the order they are visited in decides which pin pairs
// are routed first, and it must not depend on where the allocator happened to put them.
struct PinLess {
  bool operator()(const Pin* a, const Pin* b) const
  { return a->name() != b->name() ? a->name() < b->name() : a < b; }
};
typedef std::set<const Pin*, PinLess> PinSet;
typedef std::map<std::string, Pin*> Pins;

// NDR cap_critical / avoid settings of a net (README, "Capacitance and coupling cost"), kept in a table beside the
// nets so that a net without them costs nothing.
struct NetCoupling {
  double capWeight{0};
  std::vector<std::string> avoidNames;
  std::vector<const class Net*> aggressors;
  int avoidDist{0};
  double avoidWeight{0};
};

// One NDR "lengths" entry of a net: the metal centreline from one pin to another against its target (router units).
struct LengthRule {
  std::string from, to;       // pin names; both empty: the net's only two pins
  long target{0}, tolerance{0};
};

class Net {
  private:
    std::string _name;
    PinSet _pins, _vpins;
    Geom::LayerRects _routeshapeswithpins, _routeshapes, _obstacles;
    // The connections route() made, one by one: _routeshapes is their sum. A net with a route from elsewhere
    // (setRoute) or through a virtual pin does not have them all, and is ripped up whole (_wiresWhole false).
    struct Wire {
      const Port *a, *b;
      Geom::LayerRects shapes;
      long len;
    };
    std::vector<Wire> _wires;
    bool _wiresWhole{true};
    std::vector<size_t> connected() const;
    Router::Vias _vias;
    Geom::Rect _bbox;
    unsigned int _unroute : 1;
    std::vector<std::string> _openwires;
    bool _hopeless{false};
    bool _escflag{false};
    int _barren{0};
    unsigned int _exclude : 1;
    unsigned int _detour : 1;
    PortPairs reorderPorts() const;
    PortPairs clockRouteOrder() const;
    std::map<int, int> _ndrwidths, _ndrspaces;
    std::map<int, DRC::Direction> _ndrdirs;
    std::set<int> _preflayers;
    std::string _driver;
    std::map<int, DRC::ViaArray> _ndrvias;
    std::vector<std::pair<Port*, Geom::LayerRects>> _pinSnapshot;
    Geom::Rects _corridor, _corridorEdges;
    // drawn corridor waypoints (NDR corridor_topology), router units
    std::vector<std::pair<int, int>> _corridorTopology;
    // corridor margin in layer pitches (NDR corridor_pitch); <=0 uses the default
    int _corridorPitch{0};
    // NDR "corridor_guide_weight": pull toward the drawn line, 0 = walls only
    double _corridorGuideWeight{0};
    mutable long _rsmtlen{-1};      // Steiner tree length over the pin centres
    mutable long _mstlen{-1};       // the MST Borah started from, for comparison
    long _wirelen{0};               // routed metal centreline length
    std::vector<LengthRule> _lengthRules;                  // NDR lengths
    bool _quick{false};                                    // see setQuick
    bool _openOnly{false};         // routeOpenOnly() is under way
    bool _paired{false};                                   // see setPaired
    const std::set<int>* _gridX{nullptr};                 // see setGridLines
    const std::set<int>* _gridY{nullptr};
  public:
    Net(const std::string& name) : _name{name}, _bbox{}, _unroute{1}, _exclude{0}, _detour{0}, _driver{} {}
    ~Net()
    {
      for (auto& vp : _vpins) delete vp;
      _vpins.clear();
    }
    const PinSet& pins() const { return _pins; }
    const PinSet& virtualpins() const { return _vpins; }
    void addPin(const Pin* p) { _pins.insert(p); }
    void clearPins() { _pins.clear(); }
    // a net of a symmetric pair is routed on the full grid: thinned, its partner's mirror has fewer lines to follow
    void setPaired() { _paired = true; }
    // route a subset of the pins (one half of a self-symmetric net), then put the full set back
    void setPins(const PinSet& p) { _pins = p; }
    // a virtual pin for one routing call (the kept pieces of a symmetric partner's mirror); removeVirtualPin drops it
    const Pin* addTempVirtualPin(const Geom::LayerRects& r)
    {
      Pin *npin = new Pin(_name + "_mp_" + std::to_string(_vpins.size()), true);
      npin->copyRects(r);
      _vpins.insert(npin);
      return npin;
    }
    void removeVirtualPin(const Pin* p)
    {
      if (_vpins.erase(p)) delete p;
    }
    void addVirtualPin(const Geom::LayerRects& r)
    {
      Pin *npin = new Pin(_name + "_vp_" + std::to_string(_vpins.size()), true);
      npin->copyRects(r);
      _vpins.insert(npin);
      if (verboseAt(LogLevel::NET)) {
        COUT << "Net : " << _name << " : added virtual pin : ";
        npin->print();
      }
    }
    const std::string& name() const { return _name; }
    void route(Router::Router& r, const Geom::LayerRects& l1, const Geom::LayerRects& l2, const Geom::LayerRects& l3, const bool update, const int uu, const Geom::Rect& bbox, const std::string& modname);
    const Geom::LayerRects& routeShapesWithPins() const { return _routeshapeswithpins; }
    const Geom::LayerRects& routeShapes() const { return _routeshapes; }
    Geom::Rects rsmtCorridor(const int margin) const;
    const Geom::Rects& corridor() const { return _corridor; }
    const Geom::Rects& corridorEdges() const { return _corridorEdges; }
    Geom::LayerRects dropSameNetObstacles(const Geom::LayerRects& obs) const;
    Geom::LayerRects ownMetalShapes() const;
    // the room beyond this net's own spacing that the wide metal among `obs` needs
    Geom::LayerRects wideMetalMargin(const Router::Router& router, const std::vector<const Geom::LayerRects*>& obs) const;
    Geom::LayerRects trimWallToOwnMetal(const Geom::LayerRects& wall) const;
    bool unrouted() const { return _unroute ? true : false; }
    const std::vector<std::string>& openWires() const { return _openwires; }
    // Set once a net has gone through several whole attempts without routing a
    // single wire. Every further attempt would spend exhaustive searches on it
    // for the same answer, so it is left alone until the block is done.
    // The pre-route escape check could not clear one of this net's pins.
    bool escapeFlagged() const { return _escflag; }
    void setEscapeFlagged(const bool b) { _escflag = b; }
    bool hopeless() const { return _hopeless; }
    void setHopeless(const bool b) { _hopeless = b; }
    int barrenAttempts() const { return _barren; }
    void noteAttempt(const bool routedAnything) { _barren = routedAnything ? 0 : _barren + 1; }
    void addOpenWire(const std::string& w) { _openwires.push_back(w); }
    void clearOpenWires() { _openwires.clear(); }
    // A net needs at least two connection points (real or virtual pins) before
    // there is anything to route; single-pin nets (e.g. a global signal that
    // lands on only one instance) have no source/target pair and must not be
    // counted as unrouted.
    bool routable() const { return _pins.size() + _vpins.size() >= 2; }
    // Snapshot the pristine (pre-routing) shapes of all pin/virtual-pin ports so
    // they can be restored if the module needs to be re-routed from scratch.
    void snapshotRoutes()
    {
      _pinSnapshot.clear();
      for (auto virt : {true, false}) {
        auto& pins = virt ? _vpins : _pins;
        for (auto& pin : pins) {
          for (auto& port : pin->ports()) {
            _pinSnapshot.emplace_back(port, port->shapes());
          }
        }
      }
    }
    // the snapshotted pin-only shapes, merged by layer
    Geom::LayerRects pinSnapshotShapes() const
    {
      Geom::LayerRects out;
      for (auto& ps : _pinSnapshot) Geom::MergeLayerRects(out, ps.second);
      return out;
    }
    // Remove all routed connections: drop the route shapes, restore the ports to
    // their snapshotted pin-only shapes and mark the net unrouted again.
    void clearRoutes()
    {
      _routeshapes.clear();
      _routeshapeswithpins.clear();
      _wires.clear();
      _wiresWhole = true;
      _wirelen = 0;
      _bbox = Geom::Rect();
      _unroute = 1;
      _openwires.clear();
      for (auto& ps : _pinSnapshot) {
        ps.first->setShapes(ps.second);
      }
    }
    // Remove the connections `hit` holds for, and those that then no longer join their two ports (they ended on one
    // removed), and leave the rest; with all of them gone, or not known one by one, as clearRoutes(). The net is
    // open after it. Returns how many connections are left.
    size_t clearWires(const std::function<bool(const Geom::LayerRects&)>& hit);
    // A net's routing as it stands, to put back if a rip-up does not pay: the wires, and the ports that hold them too.
    // Covers the ports snapshotRoutes() saw, so not a net with a temporary virtual pin (a symmetric pair's).
    struct RouteState {
      Geom::LayerRects shapes, withPins;
      long wirelen{0};
      Geom::Rect bbox;
      bool unroute{true};
      std::vector<std::string> openwires;
      std::vector<Geom::LayerRects> ports;
      std::vector<Wire> wires;
      bool wiresWhole{true};
    };
    RouteState saveRoutes() const
    {
      RouteState s;
      s.shapes = _routeshapes; s.withPins = _routeshapeswithpins; s.wirelen = _wirelen; s.bbox = _bbox;
      s.unroute = _unroute ? true : false; s.openwires = _openwires;
      s.wires = _wires; s.wiresWhole = _wiresWhole;
      s.ports.reserve(_pinSnapshot.size());
      for (auto& ps : _pinSnapshot) s.ports.push_back(ps.first->shapes());
      return s;
    }
    void restoreRoutes(const RouteState& s)
    {
      _routeshapes = s.shapes; _routeshapeswithpins = s.withPins; _wirelen = s.wirelen; _bbox = s.bbox;
      _unroute = s.unroute ? 1 : 0; _openwires = s.openwires;
      _wires = s.wires; _wiresWhole = s.wiresWhole;
      for (size_t i = 0; i < _pinSnapshot.size() && i < s.ports.size(); ++i) _pinSnapshot[i].first->setShapes(s.ports[i]);
    }
    // Route the connections still open and leave the wires there are: route() then starts from the ports as they
    // stand, which hold those wires, and two ports they join are passed over.
    void routeOpenOnly(Router::Router& r, const Geom::LayerRects& l1, const Geom::LayerRects& l2, const Geom::LayerRects& l3, const int uu, const Geom::Rect& bbox, const std::string& modname)
    {
      const long len = _wirelen;
      _openOnly = true;
      route(r, l1, l2, l3, true, uu, bbox, modname);
      _openOnly = false;
      _wirelen += len;
    }
    // Rip-up's routes: held to the net's Steiner corridor, widened once, and given up after that.
    void setQuick(const bool b) { _quick = b; }
    // Grid lines the next route() calls must have, beside those the obstacles give: the tracks of a route found on
    // another grid (the trial's, or the one a ripped-up net had), which this grid need not hold. nullptr turns it off.
    void setGridLines(const std::set<int>* xs, const std::set<int>* ys) { _gridX = xs; _gridY = ys; }
    void update()
    {
      for (auto virt : {true, false}) {
        auto& pins = virt ? _vpins : _pins;
        for (auto& pin : pins) {
          for (auto& p : pin->ports()) {
            for (auto& l : p->shapes()) {
              for (auto& s : l.second) {
                _bbox.merge(s);
              }
            }
          }
        }
      }
    }
    long wirelength() const { return _wirelen; }
    // this net's own spacing rule on a layer (NDR), 0 where it has none
    int ndrSpace(const int z) const { auto it = _ndrspaces.find(z); return it == _ndrspaces.end() ? 0 : it->second; }
    // a route drawn elsewhere (a symmetric partner's mirror), installed as this net's own
    void setRoute(const Geom::LayerRects& sol, const long wirelen)
    {
      _unroute = 0;
      _openwires.clear();
      _wiresWhole = false;
      _wirelen = wirelen;
      for (auto virt : {true, false})
        for (auto& pin : (virt ? _vpins : _pins))
          for (auto& p : pin->ports()) Geom::MergeLayerRects(_routeshapeswithpins, p->shapes(), &_bbox);
      Geom::MergeLayerRects(_routeshapeswithpins, sol, &_bbox);
      Geom::MergeLayerRects(_routeshapes, sol, &_bbox);
    }
    void addWirelength(const long l) { _wirelen += l; }
    void addLengthRule(const LengthRule& r) { _lengthRules.push_back(r); }
    const std::vector<LengthRule>& lengthRules() const { return _lengthRules; }
    // Shortest way along the metal centrelines between two pins, each taken at its centre; -1 if they do not connect.
    // Vias add nothing.
    long pathLength(const Pin* a, const Pin* b, const DRC::LayerInfo& lf) const;
    long rsmtLength() const { return _rsmtlen; }
    long mstLength() const { return _mstlen; }
    int halfpm() const { return _bbox.halfpm(); }
    const Geom::Rect& bbox() const { return _bbox; }
    void addNDRWidth(const int layer, const int width) { _ndrwidths[layer] = width; }
    void addNDRSpace(const int layer, const int space) { _ndrspaces[layer] = space; }
    void addNDRDir(const int layer, const std::string& dir)
    {
      if (dir == "O" || dir == "o") _ndrdirs[layer] = DRC::Direction::ORTHOGONAL;
      else if (dir == "H" || dir == "h") _ndrdirs[layer] = DRC::Direction::HORIZONTAL;
      else if (dir == "V" || dir == "v") _ndrdirs[layer] = DRC::Direction::VERTICAL;
    }
    void addPrefLayer(const int layer) { _preflayers.insert(layer); }
    void addNDRVia(const int layer, const DRC::ViaArray& v) { _ndrvias[layer] = v; }
    void addCorridorTopology(const std::vector<std::pair<int, int>>& pts) { _corridorTopology = pts; }
    void setCorridorPitch(const int p) { _corridorPitch = p; }
    int corridorPitch() const { return _corridorPitch; }
    void setCorridorGuideWeight(const double w) { _corridorGuideWeight = w; }
    double corridorGuideWeight() const { return _corridorGuideWeight; }
    // NDR cap_critical/avoid settings (see NetCoupling); kept outside Net so that a net without them costs nothing
    void setCapWeight(const double w);
    double capWeight() const;
    void setAvoid(const std::vector<std::string>& names, const int dist, const double weight);
    const std::vector<std::string>& avoidNames() const;
    void setAggressors(const std::vector<const Net*>& a);
    const std::vector<const Net*>& aggressors() const;
    int avoidDist() const;
    double avoidWeight() const;
    void clearPrefLayer() { _preflayers.clear(); }
    void exclude() { _exclude = 1; }
    void allowDetour() { _detour = 1; }
    bool excluded() const { return _exclude ? true : false; }
    bool isDetour() const { return _detour ? true : false; }
    void setClockDriver(const std::string& driver) { _driver = driver; }
    void addObstacle(const int layer, const Geom::Rect& r) {
      COUT_AT(LogLevel::NET) << "Adding obstacle to net : " << _name << " layer : " << layer << ' ' << r.str() << '\n';
      _obstacles[layer].push_back(r);
    }
    void writeLEF(const std::string& modname, const int uu, const Geom::Rect& bbox, const Geom::LayerRects* obs[]) const;
};
typedef std::map<std::string, Net> Nets;
typedef std::vector<Net*> NetsVec;


class Instance {
  friend class Module;
  private:
    std::string _name, _modname;
    Geom::Transform _tr;
    const Module* _m;
    Pins _pins;
    Router::Vias _vias;
    void build(const bool rebuild = false);
    Geom::Rect _bbox;
  public:
    Instance(const std::string& iname = "", const std::string& mname = "", const Geom::Transform& tr = Geom::Transform()) :
      _name(iname), _modname(mname), _tr(tr), _m(nullptr), _bbox{} {}
    ~Instance();
    const Module* module() const {return _m; }
    const std::string& name() const { return _name; }
    const std::string& moduleName() const { return _modname; }
    const Geom::Transform& transform() const { return _tr; }
    Geom::Rect transform(const Geom::Rect& r) const { return _tr.transform(r); }
    void setModule(const Module* m);
    const Geom::Rect& bbox() const { return _bbox; }
};


class Module {
  friend class Netlist;
  private:
    std::string _name, _absname;
    unsigned int _leaf : 1;
    unsigned int _routed : 1;
    unsigned int _usepinwidth : 1;
    Nets _nets;
    Pins _pins;
    Instances _instances;
    Router::Vias _vias;
    std::map<const Net*, std::vector<std::pair<Instance*, std::string>>> _tmpnetpins;
    Geom::LayerRects _obstacles, _internalroutes;
    Geom::Rect _bbox;
    const int _uu;
    NetsVec _routeorder;

    // Pre-route state, captured on the first route(). _obstacles holds only the
    // LEF OBS / NDR shapes at that point; child routes and pin promotions are
    // laid on top of it, so keeping a copy is enough to route the hierarchy again
    // from the same slate.
    Geom::LayerRects _preobstacles;
    std::map<Pin*, std::vector<Geom::LayerRects>> _pinsnapshot;
    unsigned int _presaved : 1;

    // Symmetric-net constraint: route 'first' then mirror its result as a guide
    // for 'second'. orient: 0 = auto-detect from pin geometry, 1 = vertical axis
    // at x=pos, 2 = horizontal axis at y=pos (pos already in DB units).
    struct SymPair { Net* first; Net* second; int orient; int pos; };
    std::vector<SymPair> _sympairs;
    // Self-symmetric net: its metal is its own mirror image. orient as above (0 = from the pins' bbox centre);
    // pos2 is TWICE the axis coordinate in DB units, so an axis halfway between grid points stays exact.
    struct SelfSym { Net* net; int orient; long pos2; };
    std::vector<SelfSym> _selfsyms;
    // Multiplier on the cheapest per-DBU wire cost for the A* deviation penalty.
    double _devweight{4.0};

    void build();
  public:
    Module(const std::string& name, const std::string& absname, const unsigned leaf, const int uu) : _name(name), _absname{absname}, _leaf(leaf), _routed{leaf}, _usepinwidth{0}, _bbox{}, _uu{uu}, _presaved{0} {_instances.reserve(64);}
    ~Module();
    Instance* addInstance(const std::string& name, const std::string& mname, const Geom::Transform& tr)
    {
      _instances.emplace_back(new Instance(name, mname, tr)); 
      return _instances.back();
    }
    bool routed() const { return (_routed ? true : false); }
    void snapshotPreRoute()
    {
      if (_presaved) return;
      _presaved = 1;
      _preobstacles = _obstacles;
      for (auto& p : _pins) _pinsnapshot[p.second] = p.second->snapshotPorts();
    }
    // Drop everything route() produced so this hierarchy can be routed again.
    void resetRoutes()
    {
      if (!_presaved || _leaf) return;
      _obstacles = _preobstacles;
      _internalroutes.clear();
      for (auto& p : _pins) {
        auto it = _pinsnapshot.find(p.second);
        if (it != _pinsnapshot.end()) p.second->restorePorts(it->second);
      }
      for (auto& n : _nets) {
        n.second.clearRoutes();
        // a fresh design pass (corner escapes, relaxed vias) is a different
        // problem: a net retired in the last one gets its chances back
        n.second.setHopeless(false);
        n.second.noteAttempt(true);
      }
      _drcmarkers.clear();
      _drccount = 0;
      _drcplacement = 0;
      _routed = 0;
    }
    const std::string& name() const { return _name; }
    Instances& instances() { return _instances; }
    const Geom::LayerRects& obstacles() const { return _obstacles; }
    const Geom::LayerRects& internalroutes() const { return _internalroutes; }
    void setLeaf() { _leaf = 1; _routed = 1; }
    const Pins& pins() const { return _pins; }

    void setBBox(const Geom::Rect& b) { _bbox = b; }
    Pin* addPin(const std::string& name)
    {
      Pin* p{nullptr};
      auto it = _pins.find(name);
      if (_pins.find(name) == _pins.end()) {
        p = new Pin(name);
        _pins[name] = p;
      } else {
        p = it->second;
      }
      return p;
    }
    const Net& addNet(const std::string& name)
    {
      auto it = _nets.find(name);
      if (it == _nets.end()) {
        it = _nets.emplace(name, name).first;
      }
      return it->second;
    }
    Net* net(const std::string& name)
    {
      auto it = _nets.find(name);
      return (it != _nets.end()) ? &(it->second) : nullptr;
    }
    void addTmpPin(const Net* n, Instance* inst, const std::string& pname)
    {
      if(n) _tmpnetpins[n].push_back(std::make_pair(inst, pname));
    }
    Pin* getPin(const std::string& pn)
    {
      auto it = _pins.find(pn);
      return ((it != _pins.end()) ? it->second : nullptr);
    }
    void addObstacle(const int layer, const Geom::Rect& r) { _obstacles[layer].push_back(r); }
    void updateNets()
    {
      for (auto& n : _nets) {
        n.second.update();
      }
    }
    // Different nets whose pins share an identical footprint are physically the
    // same point (e.g. two instance pins placed on top of each other). Routing
    // them as separate nets must short. Instead, warn and merge them into one
    // net so they are routed connected. Returns the number of merges performed.
    int mergeCoincidentNets();

    void addNDRWidth(const int layer, const int ws, const std::string& netName = "")
    {
      if (netName.empty()) {
        for (auto& itn : _nets) itn.second.addNDRWidth(layer, ws);
      } else {
        auto n = net(netName);
        if (n) n->addNDRWidth(layer, ws);
      }
    }
    void addNDRSpace(const int layer, const int ws, const std::string& netName = "")
    {
      if (netName.empty()) {
        for (auto& itn : _nets) itn.second.addNDRSpace(layer, ws);
      } else {
        auto n = net(netName);
        if (n) n->addNDRSpace(layer, ws);
      }
    }
    void addNDRDir(const int layer, const std::string& d, const std::string& netName = "")
    {
      if (netName.empty()) {
        for (auto& itn : _nets) itn.second.addNDRDir(layer, d);
      } else {
        auto n = net(netName);
        if (n) n->addNDRDir(layer, d);
      }
    }
    void clearPrefLayer(const std::string& netName) 
    {
      auto n = net(netName);
      if (n) n->clearPrefLayer();
    }
    void addPrefLayer(const int layer, const std::string& netName = "")
    {
      if (netName.empty()) {
        for (auto& itn : _nets) itn.second.addPrefLayer(layer);
      } else {
        auto n = net(netName);
        if (n) n->addPrefLayer(layer);
      }
    }
    void addNDRVia(const int layer, const DRC::ViaArray& v, const std::string& netName = "")
    {
      if (netName.empty()) {
        for (auto& itn : _nets) itn.second.addNDRVia(layer, v);
      } else {
        auto n = net(netName);
        if (n) n->addNDRVia(layer, v);
      }
    }
    void allowDetour(const std::string& netName)
    {
      auto n = net(netName);
      if (n) n->allowDetour();
    }

    void excludeNet(const std::string& netName)
    {
      auto n = net(netName);
      if (n) COUT << "excluding net : " << n->name() << " from routing\n";
      if (n) n->exclude();
    }

    void setClockDriver(const std::string& netName, const std::string& driver)
    {
      auto n = net(netName);
      if (n) n->setClockDriver(driver);
    }

    void addVirtualPin(const std::string& netName, const Geom::LayerRects& r)
    {
      auto n = net(netName);
      if (n) n->addVirtualPin(r);
    }

    void addCorridorTopology(const std::string& netName, const std::vector<std::pair<int, int>>& pts)
    {
      auto n = net(netName);
      if (n) n->addCorridorTopology(pts);
    }

    void setCorridorPitch(const std::string& netName, const int p)
    {
      auto n = net(netName);
      if (n) n->setCorridorPitch(p);
    }
    void setCapWeight(const std::string& netName, const double w)
    {
      auto n = net(netName);
      if (n) n->setCapWeight(w);
    }
    void setAvoid(const std::string& netName, const std::vector<std::string>& names, const int dist, const double w)
    {
      auto n = net(netName);
      if (n) n->setAvoid(names, dist, w);
    }
    void setCorridorGuideWeight(const std::string& netName, const double w)
    {
      auto n = net(netName);
      if (n) n->setCorridorGuideWeight(w);
    }

    void addLengthRule(const std::string& netName, const LengthRule& r)
    {
      auto n = net(netName);
      if (n) n->addLengthRule(r);
      else CERR << "lengths : net " << netName << " not found in module " << _name << '\n';
    }

    void addNetToOrder(const std::string& netName)
    {
      auto n = net(netName);
      if (nullptr != n) _routeorder.push_back(n);
    }

    void addNetObstacle(const std::string& netName, const int layer, const Geom::Rect& r)
    {
      auto n = net(netName);
      if (nullptr != n) n->addObstacle(layer, r);
    }

    void setusepinwidth(int u) { _usepinwidth = u ? 1 : 0; }

    void addSymmetricPair(const std::string& a, const std::string& b, const int orient, const int pos)
    {
      Net* na = net(a);
      Net* nb = net(b);
      if (na == nullptr || nb == nullptr) {
        COUT << "symmetric_nets : skipping pair (" << a << ", " << b << ") -- "
             << (na ? b : a) << " not found in module " << _name << '\n';
        return;
      }
      if (na == nb) {
        COUT << "symmetric_nets : skipping pair (" << a << ", " << b << ") -- same net\n";
        return;
      }
      _sympairs.push_back(SymPair{na, nb, orient, pos});
      na->setPaired();
      nb->setPaired();
    }
    void addSelfSymmetric(const std::string& name, const int orient, const long pos2)
    {
      Net* n = net(name);
      if (n == nullptr) {
        COUT << "self_symmetric_nets : skipping " << name << " -- not found in module " << _name << '\n';
        return;
      }
      _selfsyms.push_back(SelfSym{n, orient, pos2});
    }
    void setDeviationCost(const double w) { if (w >= 0) _devweight = w; }

    void route(Router::Router& r, const std::string& outdir);

    bool hasSymPairs() const { return !_sympairs.empty() || !_selfsyms.empty(); }
    static std::chrono::nanoseconds writeTime, checkTime;   // every module's output writing and result checks
    // Nets still open after routing (routable, non-excluded, unrouted).
    int numUnrouted() const
    {
      int c = 0;
      for (auto& n : _nets)
        if (!n.second.excluded() && n.second.routable() && n.second.unrouted()) ++c;
      return c;
    }

    // Authoritative per-hierarchy routing result, from the final routed state.
    // Leaf cells have no nets to route and are skipped.
    void printRouteSummary() const
    {
      if (_leaf) return;
      COUT << "ROUTE_SUMMARY module=" << _name << " nets=" << _nets.size()
           << " unrouted=" << numUnrouted() << '\n';
      for (auto& n : _nets) {
        if (!n.second.excluded() && n.second.routable() && n.second.unrouted()) {
          COUT << "OPEN NET: " << n.first << '\n';
          for (auto& w : n.second.openWires()) {
            COUT << "  OPEN_WIRE : " << w << '\n';
          }
        }
      }
    }

    void printWirelengths() const
    {
      if (_leaf) return;
      long total = 0;
      for (auto& n : _nets) {
        if (n.second.excluded()) continue;
        const long wl = n.second.wirelength();
        const long rl = n.second.rsmtLength();
        const long ml = n.second.mstLength();
        total += wl;
        COUT << "WIRELENGTH NET " << _name << ' ' << n.first << " : " << wl;
        if (ml > 0) COUT << " mst=" << ml;
        if (rl > 0) {
          COUT << " rsmt=" << rl << " ratio=" << (static_cast<double>(wl) / rl);
        }
        COUT << '\n';
      }
      COUT << "WIRELENGTH TOTAL " << _name << " : " << total << '\n';
    }

    // Every NDR length target against the routed metal; returns {checked, off target}.
    std::pair<int, int> checkLengths(const DRC::LayerInfo& lf) const;

    const Geom::Rect& bbox() const { return _bbox; }
    void checkShort() const;
    int checkDRC(const Router::Router& router) const;
    int drcCount() const { return _drccount; }
    int drcPlacementCount() const { return _drcplacement; }
    mutable std::map<int, Geom::Rects> _drcmarkers;
    mutable int _drccount{0};
    mutable int _drcplacement{0};

    void writeDEF(const std::string& outdir, const std::string& nstr = "", const std::string& netname = "") const;
    void writeLEF(const std::string& outdir) const;

};


class Netlist {
  private:
    const int _uu;
    const DRC::LayerInfo& _lf;
    int _valid;
    Modules _modules;
    void build();
    void loadLEF(const std::string& leffile, const DRC::LayerInfo& lf);
    void readNDR(const std::string& ndrfile, const DRC::LayerInfo& lf);
    std::set<std::string> _loadedMacros;

  public:
    Netlist(const std::string& plfile, const::std::string& leffile, const DRC::LayerInfo& lf, const int uu, const std::string& ndrfile, const std::string& ildir);
    ~Netlist();
    void route(Router::Router& r, const std::string& outdir)
    {
      if (!_valid) return;
      for (auto& m : _modules) m.second->route(r, outdir);
    }
    // Route again after a settings change (corner escapes, relaxed vias), touching
    // only the hierarchies that still have open nets plus the ones that instantiate
    // them, transitively: a parent sees its children's routes as obstacles, so it
    // has to be redone when a child's routes move. Every other hierarchy keeps the
    // routes -- and the DEF/LEF -- it already produced. Returns how many were
    // re-routed.
    int reroute(Router::Router& r, const std::string& outdir, const bool symOnly = false)
    {
      if (!_valid) return 0;
      std::map<const Module*, std::vector<Module*>> parents;
      for (auto& m : _modules) {
        for (auto& i : m.second->instances()) {
          if (i->module()) parents[i->module()].push_back(m.second);
        }
      }
      std::vector<Module*> work;
      std::set<Module*> dirty;
      for (auto& m : _modules) {
        if (m.second->numUnrouted() > 0 && (!symOnly || m.second->hasSymPairs()) && dirty.insert(m.second).second)
          work.push_back(m.second);
      }
      const size_t open = work.size();
      for (size_t i = 0; i < work.size(); ++i) {     // walk up to the parents
        auto it = parents.find(work[i]);
        if (it == parents.end()) continue;
        for (auto p : it->second) if (dirty.insert(p).second) work.push_back(p);
      }
      COUT_AT(LogLevel::NET) << "re-routing " << work.size() << " of " << _modules.size()
           << " hierarchies : " << open << " with open nets, "
           << (work.size() - open) << " parent(s) of those; "
           << (_modules.size() - work.size()) << " skipped\n";
      for (auto m : work) COUT_AT(LogLevel::NET) << "  re-route : " << m->name() << '\n';
      for (auto m : work) m->resetRoutes();
      route(r, outdir);
      return static_cast<int>(work.size());
    }
    void checkShort() const
    {
      if (!_valid) return;
      for (auto& m : _modules) m.second->checkShort();
    }
    void checkDRC(const Router::Router&) const
    {
      if (!_valid) return;
      int total = 0, placement = 0;
      for (auto& m : _modules) {
        total     += m.second->drcCount();
        placement += m.second->drcPlacementCount();
      }
      COUT << "DRC_SUMMARY router-caused spacing violations = " << total << '\n';
      COUT << "DRC_SUMMARY placement spacing violations = " << placement << '\n';
    }
    // nets left open in hierarchies that route a symmetric pair
    int symUnrouted() const
    {
      if (!_valid) return 0;
      int t = 0;
      for (auto& m : _modules) if (m.second->hasSymPairs()) t += m.second->numUnrouted();
      return t;
    }
    // Total nets left open across every hierarchy after a route() call.
    int totalUnrouted() const
    {
      if (!_valid) return 0;
      int t = 0;
      for (auto& m : _modules) t += m.second->numUnrouted();
      return t;
    }
    
    void printRouteSummaries() const
    {
      if (!_valid) return;
      for (auto& m : _modules) m.second->printRouteSummary();
    }
    void printWirelengths() const
    {
      for (auto& m : _modules) m.second->printWirelengths();
    }
    void checkLengths() const
    {
      if (!_valid) return;
      int checked = 0, off = 0;
      for (auto& m : _modules) {
        const auto r = m.second->checkLengths(_lf);
        checked += r.first;
        off += r.second;
      }
      if (checked) COUT << "LENGTH_SUMMARY checked=" << checked << " off_target=" << off << '\n';
    }
};


}
#endif
