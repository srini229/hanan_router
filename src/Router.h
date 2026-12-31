#ifndef ROUTER_H_
#define ROUTER_H_
#include <cmath>
#include <chrono>
#include <algorithm>
#include <unordered_set>
#include <set>
#include <unordered_map>
#include <cstdint>
#include <new>
#include <map>
#include <queue>
#include <bitset>
#include <limits>
#include <memory>
#include <array>

#include "Util.h"
#include "Geom.h"
#include "Layer.h"

#include "polygon/polygon.hpp"

namespace bp = boost::polygon;
typedef bp::polygon_90_set_data<int> PolySet;
typedef bp::polygon_90_data<int> PPoly;
typedef bp::polygon_90_with_holes_data<int> PPolyWH;
typedef std::vector<PPoly> PPolys;
typedef std::vector<PPolyWH> PPolyWHs;
typedef bp::rectangle_data<int> PRect;
typedef std::vector<PRect> PRects ;
typedef std::map<int, PolySet> LayerPolySet ;

#define COST_MAX 1e9           // a direction or layer that is closed; above any cost a layer table gives
#define NO_VIA_COST 10000        // two layers no via joins; a via at or above it is not charged for its pads
#define UNLISTED_LAYER_COST 1000 // with preferred_layers: an unlisted layer's cost over the dearest listed layer's
#define PATTERN_MIDS 12
#define PATTERN_PAIRS 8u

namespace Router {

typedef double CostType;
const auto CostTypeMax = std::numeric_limits<CostType>::max();
class Node;

class Via {
  private:
    int _l, _u, _c;
    Geom::Point _center;
    Geom::Rect _lb, _ub, _cut, _bbox;
    Geom::Rects _cuts;
  public:
    Via(const int l, const int u, const int c, const Geom::Point& ctr = Geom::Point(0, 0)) : _l{l}, _u{u}, _c{c}, _center{ctr}, _lb{}, _ub{}, _cut{}, _bbox{} {}
    Via(const Via& via, const Geom::Point& p = Geom::Point(0, 0));
    const Geom::Rect& bbox() const { return _bbox; }
    void setLB(const Geom::Rect& r) { _lb = r; _bbox.merge(_lb); }
    void setUB(const Geom::Rect& r) { _ub = r; _bbox.merge(_ub); }
    const Geom::Rects& cuts() const { return _cuts; }
    // the cuts of an array, or the single cut: a view, so a check that walks it once per neighbour does not copy
    struct CutView {
      const Geom::Rect *b, *e;
      const Geom::Rect* begin() const { return b; }
      const Geom::Rect* end() const { return e; }
    };
    CutView cutRects() const
    {
      return _cuts.empty() ? CutView{&_cut, &_cut + 1} : CutView{_cuts.data(), _cuts.data() + _cuts.size()};
    }
    const Geom::Rect& upad() const { return _ub; }
    const Geom::Rect& lpad() const { return _lb; }
    const int u() const { return _u; }
    const int l() const { return _l; }
    const int c() const { return _c; }
    void addCuts(const Geom::Point& o, const int wx, const int wy, const int nrow = 1, const int ncol = 1, const int sx = 0, const int sy = 0);
    std::string str() const;
    void addShapes(Geom::LayerRects& lr) const;
};
typedef std::vector<std::shared_ptr<Via>> Vias;

struct ViaEscapeAttempt {
  bool accessible{false};
  int lowerLayer{-1}, upperLayer{-1}, viaLayer{-1};
  Geom::Rect lpad, upad;
  Geom::Rects cuts;
  int blockedLayer{-1};
  Geom::Rects blockingObs;
};

class CostFn {
  private:
    int _topRoutingLayer;
    std::vector<CostType> _layerHCost, _layerVCost;
    std::vector<CostType> _savedLayerHCost, _savedLayerVCost;
    std::vector<std::vector<CostType>> _layerPairCost;
    std::vector<std::vector<CostType>> _baseLayerPairCost;
    std::vector<CostType> _bendCost;
    static constexpr double BEND_PITCHES = 0.75;
    std::set<int> _preflayers;
    std::map<int, Geom::Rects> _relaxzones;
    std::map<int, std::vector<int>> _relaxuf;   // union-find over overlapping zones
    // Extent of all of a layer's zones. Both endpoints have to fall inside some
    // zone for the relaxed rate to apply, so one point outside this settles it
    // without touching the zone list.
    std::map<int, Geom::Rect> _relaxbbox;
    // ...and inside the extent, a uniform bucket grid over the zones, so a
    // lookup touches the handful of zones near the point instead of all of them.
    // A net with hundreds of pin rectangles has hundreds of zones, and relaxed()
    // is called for every cost evaluation.
    struct RelaxIndex {
      Geom::Rect bbox;
      int nx{0}, ny{0};
      long long cw{1}, ch{1};
      std::vector<std::vector<int>> cell;
    };
    mutable std::map<int, RelaxIndex> _relaxindex;
    mutable bool _relaxdirty{true};
    void buildRelaxIndex() const
    {
      _relaxindex.clear();
      for (const auto& lz : _relaxzones) {
        const auto& v = lz.second;
        if (v.empty()) continue;
        RelaxIndex ix;
        ix.bbox = _relaxbbox.at(lz.first);
        int dim = 1;
        while (dim * dim < static_cast<int>(v.size()) && dim < 128) ++dim;
        ix.nx = ix.ny = dim;
        ix.cw = std::max<long long>(1, (ix.bbox.width()  + dim - 1) / dim);
        ix.ch = std::max<long long>(1, (ix.bbox.height() + dim - 1) / dim);
        ix.cell.resize(static_cast<size_t>(dim) * dim);
        for (size_t i = 0; i < v.size(); ++i) {
          const int cx0 = cellOfCoord(v[i].xmin() - ix.bbox.xmin(), ix.cw, dim);
          const int cx1 = cellOfCoord(v[i].xmax() - ix.bbox.xmin(), ix.cw, dim);
          const int cy0 = cellOfCoord(v[i].ymin() - ix.bbox.ymin(), ix.ch, dim);
          const int cy1 = cellOfCoord(v[i].ymax() - ix.bbox.ymin(), ix.ch, dim);
          for (int cx = cx0; cx <= cx1; ++cx)
            for (int cy = cy0; cy <= cy1; ++cy)
              ix.cell[static_cast<size_t>(cy) * dim + cx].push_back(static_cast<int>(i));
        }
        _relaxindex.emplace(lz.first, std::move(ix));
      }
      _relaxdirty = false;
    }
    static int cellOfCoord(const long long off, const long long span, const int dim)
    {
      if (off <= 0) return 0;
      const long long c = off / span;
      return static_cast<int>(c >= dim ? dim - 1 : c);
    }
    // zones whose cell the point falls in; empty span means the point is outside
    const std::vector<int>* relaxCandidates(const int z, const Geom::Point& p) const
    {
      auto it = _relaxindex.find(z);
      if (it == _relaxindex.end()) return nullptr;
      const RelaxIndex& ix = it->second;
      if (!ix.bbox.contains(p, false)) return nullptr;
      const int cx = cellOfCoord(p.x() - ix.bbox.xmin(), ix.cw, ix.nx);
      const int cy = cellOfCoord(p.y() - ix.bbox.ymin(), ix.ch, ix.ny);
      return &ix.cell[static_cast<size_t>(cy) * ix.nx + cx];
    }
    CostType _minMetalCost{0};
    static int root(const std::vector<int>& uf, int a)
    {
      while (uf[a] != a) a = uf[a];
      return a;
    }
    // patternLowerBound() window per (minz,maxz); reset in updatendr()/resetdirs()
    mutable std::vector<std::vector<std::pair<int, int>>> _widenedWindowCache;
    mutable bool _widenedWindowDirty{true};
    void buildWidenedWindowCache() const
    {
      const int n = _topRoutingLayer + 1;
      _widenedWindowCache.assign(n, std::vector<std::pair<int, int>>(n, {0, 0}));
      for (int minz0 = 0; minz0 < n; ++minz0) {
        for (int maxz0 = minz0; maxz0 < n; ++maxz0) {
          int minz = minz0, maxz = maxz0;
          if (_layerHCost[minz] != _layerVCost[minz]) {
            CostType best = std::min(_layerHCost[minz], _layerVCost[minz]);
            while (maxz < _topRoutingLayer) {
              const CostType next = std::min(_layerHCost[maxz + 1], _layerVCost[maxz + 1]);
              if (next >= best) break;
              ++maxz;
              best = std::min(best, next);
            }
            while (minz > 0) {
              const CostType next = std::min(_layerHCost[minz - 1], _layerVCost[minz - 1]);
              if (next >= best) break;
              --minz;
              best = std::min(best, next);
            }
          }
          _widenedWindowCache[minz0][maxz0] = {minz, maxz};
        }
      }
      _widenedWindowDirty = false;
    }
  public:
    CostType deltaCost(const Node& n1, const Node& n2) const;
    // pair pre-ranking for patternRoute() only; wider layer window than deltaCost
    CostType patternLowerBound(const Node& n1, const Node& n2) const;
    // Admissible A* bound (deltaCost() and patternLowerBound() are not).
    CostType admissibleBound(const Node& n1, const Node& n2) const;
    void markCostTablesDirty() { _widenedWindowDirty = true; }
    CostFn(const DRC::LayerInfo& lf);
    void setViaPitches(const double pitches, const DRC::LayerInfo& lf);
    void setViaFromResistance(const DRC::LayerInfo& lf);
    void setRelaxFloor(const CostType c) { if (c > 0 && c < COST_MAX) _minMetalCost = c; }
    // Between two different layers and two different points deltaCost is never relaxed: its per-unit costs and its via
    // sum depend on the layer pair alone. Per pair (a * (top + 1) + b): the horizontal and vertical unit costs and the
    // vias, as deltaCost takes them, less only the half via it adds for a route that turns.
    void layerPairBounds(std::vector<CostType>& h, std::vector<CostType>& v, std::vector<CostType>& via) const
    {
      const int n = _topRoutingLayer + 1;
      h.assign(n * n, 0); v.assign(n * n, 0); via.assign(n * n, 0);
      for (int a = 0; a < n; ++a)
        for (int b = 0; b < n; ++b) {
          if (a == b) continue;
          int minz = std::min(a, b), maxz = std::max(a, b);
          if (_layerHCost[minz] != _layerVCost[minz]) {
            if (minz < _topRoutingLayer) maxz = minz + 1;
            else minz -= 1;
          }
          CostType mh = COST_MAX, mv = COST_MAX;
          for (int i = minz; i <= maxz; ++i) { mh = std::min(mh, _layerHCost[i]); mv = std::min(mv, _layerVCost[i]); }
          h[a * n + b] = mh >= COST_MAX ? _minMetalCost : mh;
          v[a * n + b] = mv >= COST_MAX ? _minMetalCost : mv;
          CostType c = 0;
          for (int i = std::min(a, minz); i < std::max(a, minz); ++i) c += _layerPairCost[i][i + 1];
          for (int i = minz; i < maxz; ++i) c += _layerPairCost[i][i + 1];
          for (int i = std::min(b, maxz); i < std::max(b, maxz); ++i) c += _layerPairCost[i][i + 1];
          via[a * n + b] = c;
        }
    }
    // On one layer, between two points apart in both x and y, with the first in no relax zone (relaxableAt), deltaCost
    // takes the general route: the layer's window of unit costs, its vias, and for a turn up to half a via more. Per
    // layer: those unit costs and vias, a bound that is deltaCost itself less only that half via.
    void sameLayerBounds(std::vector<CostType>& h, std::vector<CostType>& v, std::vector<CostType>& via) const
    {
      const int n = _topRoutingLayer + 1;
      h.assign(n, 0); v.assign(n, 0); via.assign(n, 0);
      for (int z = 0; z < n; ++z) {
        int minz = z, maxz = z;
        if (_layerHCost[minz] != _layerVCost[minz]) {
          if (minz < _topRoutingLayer) maxz = minz + 1;
          else minz -= 1;
        }
        CostType mh = COST_MAX, mv = COST_MAX;
        for (int i = minz; i <= maxz; ++i) { mh = std::min(mh, _layerHCost[i]); mv = std::min(mv, _layerVCost[i]); }
        h[z] = mh >= COST_MAX ? _minMetalCost : mh;
        v[z] = mv >= COST_MAX ? _minMetalCost : mv;
        CostType c = 0;
        for (int i = std::min(z, minz); i < std::max(z, minz); ++i) c += _layerPairCost[i][i + 1];
        for (int i = minz; i < maxz; ++i) c += _layerPairCost[i][i + 1];
        for (int i = std::min(z, maxz); i < std::max(z, maxz); ++i) c += _layerPairCost[i][i + 1];
        via[z] = c;
      }
    }
    // whether relaxed() can lower a cost whose first point is (x, y) on layer z: only inside one of the layer's zones
    bool relaxableAt(const int z, const int x, const int y) const
    {
      if (_relaxzones.empty()) return false;
      if (_relaxdirty) buildRelaxIndex();
      const Geom::Point p(x, y);
      const std::vector<int>* c = relaxCandidates(z, p);
      if (!c || c->empty()) return false;
      auto it = _relaxzones.find(z);
      if (it == _relaxzones.end()) return false;
      for (const int i : *c) if (it->second[i].contains(p, false)) return true;
      return false;
    }
    int layerCount() const { return _topRoutingLayer + 1; }
    // the least any unit of wire length can cost: a lower bound on deltaCost per unit of Manhattan distance
    CostType unitLowerBound() const
    {
      CostType u = _minMetalCost;
      for (int i = 0; i <= _topRoutingLayer; ++i) u = std::min(u, std::min(_layerHCost[i], _layerVCost[i]));
      return std::max<CostType>(u, 0);
    }
    void clearRelaxZones()
    { _relaxzones.clear(); _relaxuf.clear(); _relaxbbox.clear(); _relaxindex.clear(); _relaxdirty = true; }
    void addRelaxZone(const int z, const Geom::Rect& r)
    {
      auto& v = _relaxzones[z];
      auto& uf = _relaxuf[z];
      _relaxbbox[z].merge(r);
      _relaxdirty = true;
      const int idx = static_cast<int>(v.size());
      v.push_back(r);
      uf.push_back(idx);
      for (int i = 0; i < idx; ++i) {
        if (v[i].overlaps(r)) {
          const int a = root(uf, i), b = root(uf, idx);
          if (a != b) uf[a] = b;
        }
      }
    }
    CostType relaxed(const CostType base, const int z, const int x1, const int y1,
                     const int x2, const int y2) const
    {
      if (base <= _minMetalCost || _relaxzones.empty()) return base;
      if (_relaxdirty) buildRelaxIndex();
      const Geom::Point p1(x1, y1), p2(x2, y2);
      const std::vector<int>* c1 = relaxCandidates(z, p1);
      if (!c1 || c1->empty()) return base;
      const std::vector<int>* c2 = relaxCandidates(z, p2);
      if (!c2 || c2->empty()) return base;
      auto it = _relaxzones.find(z);
      if (it == _relaxzones.end()) return base;
      const auto& v = it->second;
      const auto& uf = _relaxuf.at(z);
      int g1[8], g2[8];
      int n1 = 0, n2 = 0;
      for (const int i : *c1) {
        if (n1 >= 8) break;
        if (v[i].contains(p1, false)) g1[n1++] = root(uf, i);
      }
      if (n1 == 0) return base;
      for (const int i : *c2) {
        if (n2 >= 8) break;
        if (v[i].contains(p2, false)) g2[n2++] = root(uf, i);
      }
      for (int a = 0; a < n1; ++a)
        for (int b = 0; b < n2; ++b)
          if (g1[a] == g2[b]) return _minMetalCost;
      return base;
    }
    bool isVert(const int l) const { return _layerVCost[l] <= _layerHCost[l]; }
    bool isHor(const int l) const { return _layerHCost[l] <= _layerVCost[l]; }
    int topRoutingLayer() const { return _topRoutingLayer; }

    void addViaPadCost(const int z1, const int z2, const CostType c)
    {
      if (z1 < 0 || z2 < 0 || _baseLayerPairCost.empty()) return;
      if (_baseLayerPairCost[z1][z2] < NO_VIA_COST) _layerPairCost[z1][z2] = _baseLayerPairCost[z1][z2] + c;
      if (_baseLayerPairCost[z2][z1] < NO_VIA_COST) _layerPairCost[z2][z1] = _baseLayerPairCost[z2][z1] + c;
    }
    CostType offCentreEscapeCost(const int dist) const
    {
      return (_minMetalCost * dist) / ESCAPE_OFFCENTRE_DIV;
    }
    static const int ESCAPE_OFFCENTRE_DIV = 4;
    static const int SMALL_PIN_WIDTHS = 10;
    CostType hcost(int i) const { return _layerHCost[i]; }
    CostType vcost(int i) const { return _layerVCost[i]; }
    void updatendr(const std::map<int, DRC::Direction>& ndrdir, const std::set<int>& preflayers);
    void resetdirs() {
      if (!_savedLayerHCost.empty()) _layerHCost = _savedLayerHCost;
      if (!_savedLayerVCost.empty()) _layerVCost = _savedLayerVCost;
      _preflayers.clear();
      _widenedWindowDirty = true;
    }
};

class Router;

enum Direction
{
  DOWN = 0, UP, EAST, WEST, NORTH, SOUTH, MAXDIR
};

class Node {
#if DEBUG
  public:
    static size_t _nodectr;
#endif
  private:
    friend class Router;
    int _x, _y, _z;
    int _hwx, _hwy;
    int _pen{0};         // off-centre escape penalty, charged on arrival while a target
    CostType _fcost, _tcost;
    Node const* _parent;
    const Via *_upVia, *_dnVia;
    std::bitset<MAXDIR> _expanddir;
    bool _noVia{false};
    bool _tgt{false};
    unsigned char _escAxis{0};   // boundary escape: 1 leaves/arrives east-west only, 2 north-south only
    // 1: no via up is legal here, 2: none down. Legality depends on the point and the search's obstacles, not on the
    // parent, so a node that found none does not ask again when a cheaper parent reaches it.
    unsigned char _viaNone{0};
    // membership of the search's source (bit 1) and target (bit 2) sets, valid while _memgen is the generation the
    // router's flat copies were built at; nodes are unique per point, so this is the coordinate test those copies made
    unsigned long _memgen{0};
    unsigned char _membits{0};
    // This node's slot in the priority queue, -1 when not queued. Holding it on
    // the node is what makes re-prioritising O(1) to locate: the queue never has
    // to be searched for the entry.
    int _pqidx{-1};
    Node(const int x = 0, const int y = 0, const int z = -1,
        const CostType fcost = -1, const CostType tcost = -1, Node const* parent = nullptr,
        const int pen = 0)
      : _x(x), _y(y), _z(z), _hwx{0}, _hwy{0}, _pen(pen), _fcost(fcost), _tcost(tcost),
      _parent(parent), _upVia(nullptr), _dnVia(nullptr)
      {
        _expanddir.reset();
#if DEBUG
        ++_nodectr;
#endif
      }

    ~Node()
    {
      delete _upVia;
      delete _dnVia;
#if DEBUG
      --_nodectr;
#endif
    }
  public:
    bool closed() const { return _expanddir.none(); }
    int x() const { return _x; }
    int y() const { return _y; }
    int z() const { return _z; }
    Node const* parent() const { return _parent; }
    void sethwx(const int hwx) { _hwx = hwx; }
    void sethwy(const int hwy) { _hwy = hwy; }
    int hwx() const { return _hwx; }
    int hwy() const { return _hwy; }

    bool viadown()     const { return _expanddir.test(DOWN); }
    bool viaup()       const { return _expanddir.test(UP); }
    bool expandeast()  const { return _expanddir.test(EAST); }
    bool expandwest()  const { return _expanddir.test(WEST); }
    bool expandnorth() const { return _expanddir.test(NORTH); }
    bool expandsouth() const { return _expanddir.test(SOUTH); }

    void expand(const int dir, const bool val) { if (dir < MAXDIR) _expanddir.set(dir, val); }
    int pqidx() const { return _pqidx; }
    void setPQIdx(const int i) { _pqidx = i; }
    bool noVia() const { return _noVia; }
    void setNoVia() { _noVia = true; }
    int pen() const { return _pen; }
    bool tgt() const { return _tgt; }
    void setTgt(const bool t) { _tgt = t; }
    int escAxis() const { return _escAxis; }
    void setEscAxis(const int a) { _escAxis = static_cast<unsigned char>(a); }
    // a move between this node and (x, y, z) runs along its boundary escape axis
    bool alongEscAxis(const int x, const int y, const int z) const
    { return !_escAxis || (z == _z && (_escAxis == 1 ? y == _y : x == _x)); }
    void setexpand() { _expanddir.set(); }
    void resetexpand() { _expanddir.reset(); }

    const Via* upVia() const { return _upVia; }
    const Via* dnVia() const { return _dnVia; }
    void upVia(const Via* v) 
    {
        if (_upVia) {
          delete _upVia;
          _upVia = nullptr;
        }
        _upVia = v;
    }
    void dnVia(const Via* v)
    {
        if (_dnVia) {
          delete _dnVia;
          _dnVia = nullptr;
        }
        _dnVia = v;
    }

    CostType fcost() const { return _fcost; }
    CostType cost()  const { return _fcost + _tcost;  }
    void setFCost(CostType fcost) { _fcost = fcost; }
    void setTCost(CostType tcost) { _tcost = tcost; }
    void setParent(const Node* n) { _parent = n; }
    void print(const std::string& s) const
    {
      COUT << s << "(" << _x << ',' << _y << ',' << _z << ") cost : (" << _fcost << ',' << _tcost <<  ',' << cost() << ") ";
      if (_expanddir.test(NORTH)) COUT << " N";
      if (_expanddir.test(SOUTH)) COUT << " S";
      if (_expanddir.test(EAST))  COUT << " E";
      if (_expanddir.test(WEST))  COUT << " W";
      if (_expanddir.test(UP))    COUT << " VU";
      if (_expanddir.test(DOWN))  COUT << " VD";
      COUT << '\n';
    }
};
typedef std::vector<Node*> NodePtrVec;
typedef std::vector<const Node*> NodeCPtrVec;
typedef std::vector<Node> NodeVec;
struct NodeComp {
  bool operator () (const Node* n1, const Node* n2) const
  {
    if (n1->x() == n2->x()) {
      if (n1->y() == n2->y()) {
        return n1->z() < n2->z();
      }
      return n1->y() < n2->y();
    }
    return n1->x() < n2->x();
  }
};
struct NodeCostComp {
  bool operator() (const Node* n1, const Node* n2) const
  {
    if (n1 != nullptr && n2 != nullptr) {
      if (n1->cost() == n2->cost()) {
        if (n1->fcost() == n2->fcost()) {
          return NodeComp()(n1, n2);
        }
        return n1->fcost() > n2->fcost();
      }
      return n1->cost() < n2->cost();
    }
    if (n1 == nullptr) return true;
    return false;
  }
};

typedef std::pair<int, int> IntPair;
struct IntPairComp {
  bool operator() (const IntPair& p1, const IntPair& p2) const
  {
    if (p1.first == p2.first) return p1.second < p2.second;
    return p1.first < p2.first;
  }
};
// Free intervals along one grid line, sorted by start and kept disjoint. Every
// consumer scans it linearly, and a grid build allocates one of these per line
// per layer -- twice per search -- so a contiguous buffer beats a tree here on
// both counts.
typedef std::vector<IntPair> IntRangeSet;
// One layer's Hanan lines, by coordinate, each with the ranges along it that are free. Built once per search and then
// only read, in the inner loop, so the lines sit sorted in one array rather than in a tree: the same reads as the
// std::map it replaces (find, lower_bound, upper_bound, in-order iteration), without a pointer chase per step.
class HananLines {
  public:
    typedef std::pair<int, IntRangeSet> value_type;
    typedef std::vector<value_type>::const_iterator const_iterator;
    typedef const_iterator iterator;
    HananLines() = default;
    HananLines& operator=(const std::map<int, IntRangeSet>& m)
    {
      _v.assign(m.begin(), m.end());
      return *this;
    }
    bool empty() const { return _v.empty(); }
    size_t size() const { return _v.size(); }
    const_iterator begin() const { return _v.begin(); }
    const_iterator end() const { return _v.end(); }
    const_iterator lower_bound(const int k) const
    {
      return std::lower_bound(_v.begin(), _v.end(), k, [](const value_type& a, const int b) { return a.first < b; });
    }
    const_iterator upper_bound(const int k) const
    {
      return std::upper_bound(_v.begin(), _v.end(), k, [](const int a, const value_type& b) { return a < b.first; });
    }
    const_iterator find(const int k) const
    {
      auto it = lower_bound(k);
      return (it != _v.end() && it->first == k) ? it : _v.end();
    }
  private:
    std::vector<value_type> _v;
};
typedef std::set<Node*, NodeComp> NodeSet;
// Binary min-heap whose elements know where they are (Node::_pqidx). A node
// whose cost improves sifts up from its own slot, so the queue is never searched
// and never holds a superseded copy.
typedef std::vector<Node*> PriorityQueue;
// Nodes are looked up by coordinate several times per expansion, so the layer
// maps are hashed rather than ordered -- nothing ever iterates them in order.
inline uint64_t nodeKey(const int x, const int y)
{
  const uint64_t k = (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32)
                   | static_cast<uint32_t>(y);
  // splitmix64 finaliser: coordinates are multiples of the manufacturing grid,
  // so the low bits are poorly distributed on their own
  uint64_t h = k + 0x9e3779b97f4a7c15ULL;
  h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9ULL;
  h = (h ^ (h >> 27)) * 0x94d049bb133111ebULL;
  return h ^ (h >> 31);
}
struct NodeKeyHash {
  size_t operator() (const uint64_t k) const { return static_cast<size_t>(k); }
};
// Node lookup by nodeKey: open addressing with linear probing in one slot array (the keys are already mixed, so the
// low bits index it), and the list of filled slots so that clearing costs what was filled, not the capacity.
class NodeTable {
  private:
    struct Slot { uint64_t k; Node* v; };
    std::vector<Slot> _slots;
    std::vector<size_t> _used;
    size_t _mask{0};
    void grow()
    {
      std::vector<Slot> old;
      old.swap(_slots);
      _slots.assign(old.empty() ? 1024 : old.size() * 2, Slot{0, nullptr});
      _mask = _slots.size() - 1;
      _used.clear();
      for (auto& s : old) if (s.v) put(s.k, s.v);
    }
  public:
    Node* get(const uint64_t k) const
    {
      if (_used.empty()) return nullptr;
      for (size_t i = k & _mask;; i = (i + 1) & _mask) {
        const Slot& s = _slots[i];
        if (!s.v) return nullptr;
        if (s.k == k) return s.v;
      }
    }
    void put(const uint64_t k, Node* v)   // k must be absent
    {
      if ((_used.size() + 1) * 2 > _slots.size()) grow();
      size_t i = k & _mask;
      while (_slots[i].v) i = (i + 1) & _mask;
      _slots[i] = Slot{k, v};
      _used.push_back(i);
    }
    template <typename F> void forEach(F f) const { for (auto i : _used) f(_slots[i].v); }
    void clear() { for (auto i : _used) _slots[i].v = nullptr; _used.clear(); }
    size_t size() const { return _used.size(); }
};
typedef std::vector<NodeTable> NodeMap;
// The search's nodes, by layer and coordinates. Most of them sit on the Hanan grid of the current search, and those are
// kept in a grid of rows: per layer and grid y, one row with a slot per grid x, laid out when first touched. A lookup
// on the grid is two short binary searches over the grid lines, which stay in cache, and one load, where the hash
// table was a cache miss per lookup on a search of millions of nodes. A node off the grid (a pin's own escape point, a
// snapped end) goes in the per-layer hash table as before. Installing a new grid moves the nodes that exist to where
// the new grid keeps them, so a node is always in exactly one place.
class NodeStore {
  private:
    NodeMap _hash;                       // per layer: nodes off the grid
    std::vector<int> _xs, _ys;           // the grid's coordinates, ascending
    int _zlo{0}, _nz{0};
    std::vector<int> _rowoff;            // ((z - _zlo) * |ys| + yi) -> first slot of its row in _cells, -1 none yet
    std::vector<Node*> _cells;           // the rows laid out so far
    std::vector<int> _rowsused;          // rows laid out, to reset them
    size_t _ongrid{0};
    static int indexOf(const std::vector<int>& v, const int c)
    {
      auto it = std::lower_bound(v.begin(), v.end(), c);
      return (it != v.end() && *it == c) ? static_cast<int>(it - v.begin()) : -1;
    }
    Node** row(const int z, const int yi, const bool make)
    {
      const size_t r = static_cast<size_t>(z - _zlo) * _ys.size() + yi;
      int off = _rowoff[r];
      if (off < 0) {
        if (!make) return nullptr;
        off = static_cast<int>(_cells.size());
        _cells.resize(_cells.size() + _xs.size(), nullptr);
        _rowoff[r] = off;
        _rowsused.push_back(static_cast<int>(r));
      }
      return _cells.data() + off;
    }
    bool onGridLayer(const int z) const { return z >= _zlo && z < _zlo + _nz; }
  public:
    // nodes on the grid's lines are kept in the grid; a slot, nullptr when the point is off the grid
    Node** slot(const int x, const int y, const int z)
    {
      if (!onGridLayer(z)) return nullptr;
      const int xi = indexOf(_xs, x);
      if (xi < 0) return nullptr;
      const int yi = indexOf(_ys, y);
      if (yi < 0) return nullptr;
      return row(z, yi, true) + xi;
    }
    Node* get(const int x, const int y, const int z) const
    {
      if (onGridLayer(z)) {
        const int xi = indexOf(_xs, x);
        const int yi = xi < 0 ? -1 : indexOf(_ys, y);
        if (yi >= 0) {
          const int off = _rowoff[static_cast<size_t>(z - _zlo) * _ys.size() + yi];
          return off < 0 ? nullptr : _cells[off + xi];
        }
      }
      return (z >= 0 && static_cast<size_t>(z) < _hash.size()) ? _hash[z].get(nodeKey(x, y)) : nullptr;
    }
    // A walk along one grid row (horizontal) or column, in ascending coordinate: the fixed line is found once and the
    // moving index only advances, so each step is a compare or two instead of a binary search.
    struct Cursor { int z{-1}, fixed{-1}; size_t k{0}; bool horiz{true}; };
    Cursor cursor(const bool horiz, const int x, const int y, const int z) const
    {
      Cursor c;
      c.horiz = horiz;
      c.z = z;
      if (onGridLayer(z)) c.fixed = horiz ? indexOf(_ys, y) : indexOf(_xs, x);
      return c;
    }
    // the slot of the point at coordinate pos along the cursor's line, nullptr when it is off the grid; pos must not
    // go down between calls on one cursor
    Node** step(Cursor& c, const int pos)
    {
      if (c.fixed < 0) return nullptr;
      const std::vector<int>& v = c.horiz ? _xs : _ys;
      while (c.k < v.size() && v[c.k] < pos) ++c.k;
      if (c.k == v.size() || v[c.k] != pos) return nullptr;
      return c.horiz ? row(c.z, c.fixed, true) + c.k : row(c.z, static_cast<int>(c.k), true) + c.fixed;
    }
    // a node that slot() said is off the grid
    void putOffGrid(const int x, const int y, const int z, Node* n) { _hash[z].put(nodeKey(x, y), n); }
    void notePut() { ++_ongrid; }
    template <typename F> void forEach(F f) const
    {
      for (auto& l : _hash) l.forEach(f);
      for (const int r : _rowsused) {
        const Node* const* p = _cells.data() + _rowoff[r];
        for (size_t i = 0; i < _xs.size(); ++i) if (p[i]) f(const_cast<Node*>(p[i]));
      }
    }
    // forget every node (the caller destroys them); the grid's lines are kept
    void clear()
    {
      for (auto& l : _hash) l.clear();
      for (const int r : _rowsused) _rowoff[r] = -1;
      _rowsused.clear();
      _cells.clear();
      _ongrid = 0;
    }
    size_t layers() const { return _hash.size(); }
    void resizeLayers(const size_t n) { _hash.clear(); _hash.resize(n); clear(); _xs.clear(); _ys.clear(); _nz = 0; _rowoff.clear(); }
    // install the grid of a search: lines xs and ys (ascending) on layers zlo..zhi; existing nodes move to their place
    void setGrid(std::vector<int> xs, std::vector<int> ys, const int zlo, const int zhi)
    {
      std::vector<Node*> keep;
      forEach([&keep](Node* n) { keep.push_back(n); });
      clear();
      _xs.swap(xs);
      _ys.swap(ys);
      _zlo = zlo;
      _nz = std::max(0, zhi - zlo + 1);
      _rowoff.assign(static_cast<size_t>(_nz) * _ys.size(), -1);
      for (Node* n : keep) {
        Node** sl = slot(n->x(), n->y(), n->z());
        if (sl) { *sl = n; ++_ongrid; }
        else putOffGrid(n->x(), n->y(), n->z(), n);
      }
    }
};
// A set of nodeKeys, probed the way NodeTable is: the keys are already mixed, so their low bits index one array.
// For the search's source and target membership tests, asked for every node it creates.
class KeySet {
  private:
    std::vector<uint64_t> _slots;     // 0 marks an empty slot; a key of 0 is kept apart in _zero
    size_t _mask{0}, _n{0};
    bool _zero{false};
  public:
    void clear() { _slots.clear(); _mask = 0; _n = 0; _zero = false; }
    void insert(const uint64_t k)
    {
      if (k == 0) { if (!_zero) { _zero = true; ++_n; } return; }
      if ((_n + 1) * 2 > _slots.size()) {
        std::vector<uint64_t> old;
        old.swap(_slots);
        _slots.assign(old.empty() ? 16 : old.size() * 2, 0);
        _mask = _slots.size() - 1;
        for (auto o : old) if (o) { size_t i = o & _mask; while (_slots[i]) i = (i + 1) & _mask; _slots[i] = o; }
      }
      size_t i = k & _mask;
      while (_slots[i]) { if (_slots[i] == k) return; i = (i + 1) & _mask; }
      _slots[i] = k;
      ++_n;
    }
    size_t count(const uint64_t k) const
    {
      if (k == 0) return _zero ? 1 : 0;
      if (_slots.empty()) return 0;
      for (size_t i = k & _mask;; i = (i + 1) & _mask) {
        if (!_slots[i]) return 0;
        if (_slots[i] == k) return 1;
      }
    }
};
bool replay(class Router& r, const std::string& leffile, const int uu, const bool detour,
    const std::string& ndrfile, const DRC::LayerInfo& lf);

// walls: the corridor keepout, kept separate from ptobs (see generateHananGrid)
Geom::Rects intersectPObstacles(const LayerPolySet& pobs, const LayerPolySet& ptobs,
                                const int layer, const Geom::Rect& query,
                                const LayerPolySet* walls = nullptr);

class Router {
  private:
    PriorityQueue _pq;
    std::vector<int> _gridposbuf;
    std::vector<size_t> _gridrunbuf, _gridrunbuf2;
    mutable Geom::Rects _viaNbrs;   // isViaValid's neighbour list, reused so a query does not allocate   // expandNode's merge of gridpos's ascending runs
    NodeSet _sources, _targets;
    // flat and hashed copies of _sources and _targets for the search, rebuilt when _tgen (moved on every change to
    // either set) no longer matches the copies' generation
    mutable std::vector<const Node*> _tvec;
    mutable std::vector<int> _txs, _tys;
    mutable std::vector<KeySet> _tset, _sset;   // per layer, by nodeKey: sets compare coordinates
    mutable unsigned long _tvecgen{0};
    unsigned long _tgen{1};
    mutable CostType _tunit{0};
    mutable std::vector<CostType> _tlbh, _tlbv, _tlbvia, _tlb, _tsh, _tsv, _tsvia;
    mutable int _tlayers{0};
    void refreshTargetIndex() const
    {
      if (_tvecgen == _tgen) return;
      _tvec.assign(_targets.begin(), _targets.end());
      auto keys = [](std::vector<KeySet>& k, const NodeSet& from) {
        for (auto& l : k) l.clear();
        for (auto* m : from) {
          if (m->z() < 0) continue;
          if (static_cast<size_t>(m->z()) >= k.size()) k.resize(m->z() + 1);
          k[m->z()].insert(nodeKey(m->x(), m->y()));
        }
      };
      keys(_tset, _targets);
      keys(_sset, _sources);
      for (auto* m : _sources) { auto* w = const_cast<Node*>(m); if (w->_memgen != _tgen) { w->_memgen = _tgen; w->_membits = 0; } w->_membits |= 1; }
      for (auto* m : _targets) { auto* w = const_cast<Node*>(m); if (w->_memgen != _tgen) { w->_memgen = _tgen; w->_membits = 0; } w->_membits |= 2; }
      _txs.clear();
      _tys.clear();
      for (auto* t : _targets) { _txs.push_back(t->x()); _tys.push_back(t->y()); }
      for (auto* v : {&_txs, &_tys}) {
        std::sort(v->begin(), v->end());
        v->erase(std::unique(v->begin(), v->end()), v->end());
      }
      _tunit = _cf.unitLowerBound();
      _cf.layerPairBounds(_tlbh, _tlbv, _tlbvia);
      _cf.sameLayerBounds(_tsh, _tsv, _tsvia);
      _tlayers = _cf.layerCount();
      _tvecgen = _tgen;
    }
    NodeStore _nodes;
    // Nodes are created and released in bulk -- thousands per search, all torn
    // down together by flushNodes -- so they come out of chunked storage rather
    // than one malloc each. The chunks themselves are kept and reused across
    // searches; only the objects in them are destroyed.
    static const size_t NODE_CHUNK = 4096;
    std::vector<char*> _nodechunks;
    size_t _nodechunk{0};      // chunk the next node comes from
    size_t _nodeinchunk{NODE_CHUNK};
    Node* allocNode(const int x, const int y, const int z, const CostType fcost,
                    const CostType tcost, const Node* parent, const int pen = 0)
    {
      if (_nodeinchunk == NODE_CHUNK) {       // current chunk full, or none yet
        if (_nodechunk == _nodechunks.size()) {
          _nodechunks.push_back(static_cast<char*>(::operator new(sizeof(Node) * NODE_CHUNK)));
        }
        _nodeinchunk = 0;
      }
      void* slot = _nodechunks[_nodechunk] + sizeof(Node) * _nodeinchunk;
      if (++_nodeinchunk == NODE_CHUNK) ++_nodechunk;   // next call takes a fresh chunk
      return new (slot) Node(x, y, z, fcost, tcost, parent, pen);
    }
    void resetNodePool() { _nodechunk = 0; _nodeinchunk = NODE_CHUNK; }
    void freeNodePool()
    {
      for (auto* c : _nodechunks) ::operator delete(c);
      _nodechunks.clear();
      resetNodePool();
    }
#if DEBUG
    std::set<Node*> _nodeset;
#endif
    Geom::LayerRects _obstacles, _tobstacles;
    LayerPolySet _pobstacles, _ptobstacles;
    // corridor walls: merged after coverHoles() so their interior is not filled
    LayerPolySet _ptobstaclesNoHole;
    LayerPolySet _psources, _ptargets;
    // Extra grid coordinates (not obstacles, not pins) seeded inside corridor
    // bands, and the bands themselves for pruning; see docs/ROUTING_NOTES.md.
    std::set<int> _seedXCoords, _seedYCoords;
    Geom::Rects _corridorBands;

    CostFn _cf;
    std::vector<HananLines> _hanangridh, _hanangridv;
    Geom::Rect _bbox, _mbox;
    const Node *_sol;
    bool _lastSolFound{false};
    std::vector<std::array<int, 6>> _exploredEdges;
    std::vector<long long> _minarea;
    std::vector<int> _widthx, _ndrwidthx, _spacex, _ndrspacex;
    std::vector<int> _drcspacex, _drcspacey;
    std::vector<int> _widthy, _ndrwidthy, _spacey, _ndrspacey;
    int _minLayer, _maxLayer, _maxRoutingLayer;
    Vias _vias;
    std::vector<Vias> _upVias, _dnVias;
    std::string _name;
    size_t _expansions{0};
    // Cumulative expansions since the last reset, across every search this
    // Router ran. Placement uses it to size a block's reorder effort.
    size_t _moduleExpansions{0};
    long _sollen{0};
    size_t _maxExpansions{100000};
    long long _deadlineNs{0};       // steady_clock ns; 0: no deadline (-deadline)
    std::vector<int> _aboveViaLayer, _belowViaLayer;
    Geom::LayerRects _sameNetCuts;
    const DRC::LayerInfo& _lf;
    std::map<const Node*, int> _endextnxmin, _endextnymin, _endextnxmax, _endextnymax;
    std::map<int, std::set<Geom::Rect>> _sourceshapes, _targetshapes;
    Geom::LayerRects _samenet;
    // Cells already covered by an accepted escape point, keyed by (layer, dir).
    // Per net; cleared with the sources and targets.
    std::map<IntPair, std::set<IntPair>> _escapecells;
    // Searches that already failed on an identical problem, per module. A* is
    // deterministic, so the same obstacles, the same entry points and the same
    // flags must fail again; skipping them cannot change any result.
    std::set<unsigned long long> _failedSearches;
    // Of those, the forward searches that failed by draining their region, with
    // the expansions it took. A drained forward search is what lets the reverse
    // one be skipped as futile; the memo has to remember that too, or a problem
    // met a second time skips its forward search and runs the reverse one to
    // its budget -- more work than the first time, for the same answer.
    std::map<unsigned long long, size_t> _drainedSearches;
    std::set<unsigned long long> _budgetSearches;   // those that failed by running out of expansions
    size_t _memoHits{0};
    std::string _modname, _netname;
    int _uu;
    Geom::LayerTree _ltree;
    std::set<int> _preflayers;
    bool _usepinwidth{false}, _debugplot{false};
    bool _useWidePatternBound{false};
    int _reorderPasses{10};
    int _ripupRounds{0};           // -ripup: rounds of rip-up and re-route on the nets an attempt leaves open; 0 off
    long long _reorderBudget{15000000};
    int _threads{1};
    bool _rsmtcorridor{false};
    int _attemptno{1};
    bool _cornerEscape{false};
    bool _relaxViaEscape{false};
    int _escapePitchMul{1};
    bool _pruneEscapes{true};
    bool _viaAlign{false};
    bool _padHaloLines{false};    // -padhalo: grid lines at the via-pad halo too
    bool _admissibleAlways{false}; // -admissible: admissibleBound() in every search
    bool _noPattern{false};        // -nopattern: skip L/Z pattern routing, A* only
    bool _softWires{false};        // -softwires: other nets' wires are not obstacles (a contention bound, not a legal route)
    bool _guideLayers{true};       // off: the symmetry guide charges planar distance only, not a pitch per layer off it
    bool _hardSym{true};           // a pair's second net is the first's exact mirror where that is legal; -guidedsym off
    bool _satPoint{false};         // -satpoint: escape certificate uses the point model
    bool _reserveExcluded{false};  // -reserveexcluded: reserve an escape for every pin of an excluded net
    bool _viaRotate{true};         // -noviarotate: offer each single-cut via only as the layer file draws it
    bool _seedCorridor{true};      // -noseed clears it
    bool _satFirst{false};
    int _gridprune{GRID_PRUNE};    // -gridprune: where grid lines are denser, keep one per this % of the smallest pitch
    bool _trialSearch{false};      // a rip-up's search, one of very many: no pass on the coarse grid
    bool _fineGrid{false};         // the net being routed has a symmetric partner: its grid is not thinned, its pin escapes always are
    bool _fullGridRetry{false};    // -fullgridretry: what finds no way on a thinned grid is searched once more on the full one
    bool _abutEscape{false};
    mutable size_t _abutSeen{0}, _abutAllowed{0};
    // Raw (un-bloated) obstacle rects touching a pin, cached per pin: the pads of
    // every candidate via at that pin ask the same question.
    mutable std::map<std::pair<int, IntPair>, Geom::Rects> _rawnear;
    const Geom::Rects& rawNear(const int l, const Geom::Rect& pin) const
    {
      const auto key = std::make_pair(l, std::make_pair(pin.xmin(), pin.ymin()));
      auto it = _rawnear.find(key);
      if (it != _rawnear.end()) return it->second;
      return _rawnear.emplace(key,
        intersectPObstacles(_pobstacles, _ptobstacles, l, pin.bloatby(1, 1), &_ptobstaclesNoHole)).first->second;
    }
    int _hopelessAfter{3};
    int _maxSeedPolys{0};
    bool _seedPolysAlways{false};
    // Transient per-net state: only true while findSol() is retrying a still-
    // unrouted net's own pin escape via with relaxed spacing (see isViaValid).
    // Reset to false at the top of every findSol() call.
    bool _relaxSrcViaEscape{false};
    bool _relaxTgtViaEscape{false};
    static const int MIN_ESCAPE_SPACE = 5;
    // How far around a pin the on-layer cost is relaxed, in multiples of that
    // layer's spacing. Two spacings covers a hop to a pin one or two tracks away,
    // which is the case where escaping to another layer costs a via pair to cross
    // a gap the via's own pad would have bridged.
    static const int RELAX_PIN_SPACINGS = 2;
    // How close a pin's extent must be to the routing width, as a percentage, for
    // its escapes to be offered on the centre line only. At 100 every pin
    // qualifies, so escapes are always centred rather than pushed to the edges.
    static const int PIN_CENTRE_ESCAPE_PCT = 100;
    static bool centreEscapeOnly(const int extent, const int w)
    {
      return 100 * std::abs(extent - w) <= PIN_CENTRE_ESCAPE_PCT * std::max(extent, w);
    }
    // In the default centre-track pin escape, if a shape's centre track yields
    // this few (or fewer) candidate points, the corner/edge escape points are
    // added too -- so a nearly-blocked pin gets a way out on the very first
    // attempt instead of failing, forcing a (useless) reorder retry, and only
    // then getting corner points from a second, design-wide pass.
    static const size_t MIN_ESCAPE_POINTS = 5;
    // When set, Net::route writes a debug LEF (pins = sources/targets + the three
    // obstacle sets the search faced) for any net it leaves open; used in the
    // final pass so remaining opens can be inspected.
    bool _dumpOpenNets{false};

    // Optional "guide" geometry (the mirrored route of a symmetric partner net).
    // When set, the A* g-cost is biased by each node's distance from the guide so
    // the route is pulled toward it -- making a symmetric pair appear mirrored.
    // Empty / weight 0 -> _hasGuide false -> zero effect on cost (default).
    Geom::LayerRects _guide;
    std::map<int, Geom::Rects> _guideByLayer;
    Geom::Rects _guideAll;
    CostType _guideWeight{0};
    int _guidePitch{0};   // >0: per-unit-length mode, deviation measured in these units
    bool _hasGuide{false};

    // NDR cap_critical / avoid, added to any guide: a rate per layer, and soft zones at _zoneWeight (full) or half
    // of it, integrated along each edge; the zone boundaries are grid lines
    std::vector<CostType> _netCapExtra;
    std::vector<Geom::Rects> _zoneFull, _zoneHalf;
    std::set<int> _zoneXCoords, _zoneYCoords;   // zone boundaries: always grid lines, never thinned
    CostType _zoneWeight{0};
    bool _hasNetExtra{false};
    // length of the segment (a..b along the axis, at c across it) strictly inside the union of rs
    static long coveredLength(const Geom::Rects& rs, const bool horiz, const int c, int a, int b)
    {
      if (a > b) std::swap(a, b);
      std::vector<std::pair<int, int>> iv;
      for (const auto& r : rs) {
        const int lo = horiz ? r.xmin() : r.ymin(), hi = horiz ? r.xmax() : r.ymax();
        const int clo = horiz ? r.ymin() : r.xmin(), chi = horiz ? r.ymax() : r.xmax();
        if (c <= clo || c >= chi) continue;
        const int s = std::max(a, lo), e = std::min(b, hi);
        if (s < e) iv.emplace_back(s, e);
      }
      if (iv.empty()) return 0;
      std::sort(iv.begin(), iv.end());
      long len = 0;
      int cs = iv[0].first, ce = iv[0].second;
      for (size_t i = 1; i < iv.size(); ++i) {
        if (iv[i].first > ce) { len += ce - cs; cs = iv[i].first; ce = iv[i].second; }
        else ce = std::max(ce, iv[i].second);
      }
      return len + (ce - cs);
    }
    CostType netExtraCost(const Node& p, const Node& n) const
    {
      if (p.z() != n.z()) return 0;
      const int z = n.z();
      const bool horiz = (p.y() == n.y());
      const long len = std::abs(n.x() - p.x()) + std::abs(n.y() - p.y());
      if (len <= 0) return 0;
      CostType c = 0;
      if (z < static_cast<int>(_netCapExtra.size())) c += _netCapExtra[z] * len;
      if (_zoneWeight > 0) {
        const int at = horiz ? n.y() : n.x();
        const int a = horiz ? p.x() : p.y(), b = horiz ? n.x() : n.y();
        if (z < static_cast<int>(_zoneFull.size()) && !_zoneFull[z].empty())
          c += _zoneWeight * coveredLength(_zoneFull[z], horiz, at, a, b);
        if (z < static_cast<int>(_zoneHalf.size()) && !_zoneHalf[z].empty())
          c += 0.5 * _zoneWeight * coveredLength(_zoneHalf[z], horiz, at, a, b);
      }
      return c;
    }

    Node* createNodeOn(NodeStore::Cursor& c, const int x, const int y, const int z, const Node* parent);
    Node* createNode(const int x = 0, const int y = 0, const int z = 0,
        const Node* parent = nullptr, const int fcost = -1, const int tcost = -1, const int pen = 0);

    void evalFCost(Node* n)
    {
      CostType fcost{0};
      if (n->parent()) {
        fcost = _cf.deltaCost(*n, *(n->parent())) + n->parent()->fcost();
        auto p = n->parent();
        auto gp = p->parent();
        bool sameLayerBend{false};
        if (gp && ((gp->x() != p->x() && p->x() == n->x()) || (gp->y() != p->y() && p->y() == n->y()))) {
          fcost += 1;
          sameLayerBend = true;
        }
        if (!sameLayerBend) {
          auto ggp = gp ? gp->parent() : nullptr;
          if (ggp && ((ggp->x() != p->x() && p->x() == n->x()) || (ggp->y() != p->y() && p->y() == n->y()))) {
            fcost += 1;
          }
        }
      }
      // Guide bias: per node (symmetry guide, _guidePitch == 0) or integrated
      // per unit length along the edge (corridor guide, _guidePitch > 0).
      if (_hasGuide) {
        if (_guidePitch > 0) {
          if (n->parent() && n->parent()->z() == n->z()) {
            const Node* p = n->parent();
            const long len = std::abs(n->x() - p->x()) + std::abs(n->y() - p->y());
            if (len > 0) {
              const CostType d0 = guideDeviation(p->x(), p->y(), n->z());
              const CostType dm = guideDeviation((p->x() + n->x()) / 2, (p->y() + n->y()) / 2, n->z());
              const CostType d1 = guideDeviation(n->x(), n->y(), n->z());
              fcost += _guideWeight * ((d0 + 4 * dm + d1) / 6) * len / _guidePitch;
            }
          }
        } else {
          fcost += _guideWeight * guideDeviation(n->x(), n->y(), n->z());
        }
      }
      if (_hasNetExtra && n->parent()) fcost += netExtraCost(*n->parent(), *n);
      if (n->tgt()) fcost += n->pen();
      n->setFCost(fcost);
      /*CostType bends{0};
      const Node* p = n;
      int prev{0};
      int count{0};
      while (p) {
        auto par = p->parent();
        if (par) {
          if (prev == 0) {
            if (p->x() == par->x()) {
              prev = 1;
            } else if (p->y() == par->y()) {
              prev = 2;
            }
          } else {
            if (prev == 1) {
              if (p->x() != par->x()) {
                prev = 2;
                ++bends;
              }
            } else {
              if (p->y() != par->y()) {
                prev = 1;
                ++bends;
              }
            }
          }
        }
        if (++count > 100) break;
        p = par;
      }
      n->setBCost(bends);*/
    }

    void evalTCost(Node* n)
    {
      CostType tcost = CostTypeMax;
      // admissible bound under a corridor guide; deltaCost() elsewhere for speed
      if (_admissibleAlways || (_hasGuide && _guidePitch > 0)) {
        for (auto& t : _targets) tcost = std::min(tcost, _cf.admissibleBound(*n, *t));
        n->setTCost(tcost);
        return;
      }
      // exact minimum over the targets: deltaCost is at least the unit bound times the Manhattan distance, so the target
      // nearest by that bound is priced first and any target whose bound cannot beat the best so far is skipped
      refreshTargetIndex();
      // a lower bound per target: the layer-pair costs between two layers, the cheapest unit on the node's own layer
      _tlb.resize(_tvec.size());
      size_t first = 0;
      // same layer, off both axes, outside any relax zone: the bound with the window's vias in it, which deltaCost
      // reaches but for half a via -- without them every target a bend's vias away was priced in full
      const bool sameTight = n->z() >= 0 && n->z() < _tlayers && !_cf.relaxableAt(n->z(), n->x(), n->y());
      for (size_t i = 0; i < _tvec.size(); ++i) {
        const Node* t = _tvec[i];
        const long dx = std::labs(static_cast<long>(n->x()) - t->x()), dy = std::labs(static_cast<long>(n->y()) - t->y());
        if (dx == 0 && dy == 0) {
          _tlb[i] = 0;                    // a via straight up or down: deltaCost prices it on its own
        } else if (t->z() != n->z() && n->z() < _tlayers && t->z() < _tlayers) {
          const int k = n->z() * _tlayers + t->z();
          _tlb[i] = _tlbh[k] * dx + _tlbv[k] * dy + _tlbvia[k];
        } else if (sameTight && t->z() == n->z() && dx > 0 && dy > 0) {
          const int z = n->z();
          _tlb[i] = _tsh[z] * dx + _tsv[z] * dy + _tsvia[z];
        } else {
          _tlb[i] = _tunit * (dx + dy);
        }
        if (_tlb[i] < _tlb[first]) first = i;
      }
      if (!_tvec.empty()) tcost = _cf.deltaCost(*n, *_tvec[first]);
      const CostType slack = 1e-9 * (1 + std::abs(tcost));   // the bound and deltaCost may round apart under -ffast-math
      for (size_t i = 0; i < _tvec.size(); ++i) {
        if (i == first || _tlb[i] - slack >= tcost) continue;
        tcost = std::min(tcost, _cf.deltaCost(*n, *_tvec[i]));
      }
      n->setTCost(tcost);
    }

    void evalCost(Node* n) { evalFCost(n); evalTCost(n); }

    void insertToPQ(const Node* n);
    static bool inPQ(const Node* n) { return n->pqidx() >= 0; }
    void clearPQ()
    {
      for (auto* n : _pq) n->setPQIdx(-1);
      _pq.clear();
    }
    Node* popPQ();
    void pqSiftUp(int i);
    void pqSiftDown(int i);
    void pqPlace(Node* n, const int i) { _pq[i] = n; n->setPQIdx(i); }
    // A node's cost only ever improves, so re-prioritising is a sift up.
    void pqImproved(Node* n) { if (inPQ(n)) pqSiftUp(n->pqidx()); }

    void invertRange(IntRangeSet& s, const bool vert);
    void insertRange(IntRangeSet& s, const IntPair& r);
    void expandNode(const Node* n);
    void generateHananGrid();
    void checkAndInsert(Node* newn, const Node* n);
    int snap(const Node* n, const bool vert, const bool up) const;
    void getTargetGrid(std::vector<int>& s, const Node* n, const bool vert, const int snapc);
    void getAdjacentGrid(std::vector<int>& s, const Node* n, const bool above, const bool up, const int snapc);
    void getCrossGrid(std::vector<int>& s, const Node* n, const bool vert, const int snapc);
    void flushNodes()
    {
      clearPQ();
      ++_tgen;              // the flat target copy points at nodes about to be destroyed
      _nodes.forEach([&](Node* n) {
        n->~Node();
#if DEBUG
        _nodeset.erase(n);
#endif
      });
      _nodes.clear();
      resetNodePool();   // storage stays, the objects in it are gone
      // The maps above were cleared, which keeps their bucket arrays. Destroying
      // and rebuilding the vector would throw those away and make every wire
      // rehash its way back up from zero buckets -- the cost of that grows with
      // the design, so per-expansion cost degrades as blocks get larger.
      if (_nodes.layers() != static_cast<size_t>(_maxLayer) + 1) _nodes.resizeLayers(_maxLayer + 1);
      // these maps are keyed by Node*, which are gone now
      _endextnxmin.clear();
      _endextnymin.clear();
      _endextnxmax.clear();
      _endextnymax.clear();
      if (verboseLog()) COUT << "flushing nodes\n";
#if DEBUG
      COUT << " remaining " << Node::_nodectr << ' ' << _nodeset.size() << "\n";
      for (auto& n : _nodeset) {
        n->print("rem node : ");
      }
#endif
      _expansions = 0;
      _bbox = Geom::Rect();
    }
    Geom::PointWidthSet findValidPoints(const Geom::Rect& r, const int z, const Direction dir) const;
    Geom::PointWidthSet findBoundaryPoints(const Geom::Rect& r, const int z, const Direction dir,
        const Geom::PointWidthSet& centre) const;

    bool isTarget(const Node* n) const { refreshTargetIndex(); return n->_memgen == _tvecgen && (n->_membits & 2); }
    bool isSource(const Node* n) const { refreshTargetIndex(); return n->_memgen == _tvecgen && (n->_membits & 1); }
    static bool inKeys(const std::vector<KeySet>& s, const Node* n)
    {
      return n->z() >= 0 && static_cast<size_t>(n->z()) < s.size() && s[n->z()].count(nodeKey(n->x(), n->y())) > 0;
    }
    // Coordinate-based counterparts of isSource/isTarget, used to recognise a
    // pin's own escape via from the *other* side of the via check: isViaValid
    // is called on the node the search is expanding FROM, which for a via that
    // lands ON a source/target pin (e.g. the final via-down onto a target pin
    // approached from the layer above) is the adjacent layer's node, not the
    // pin node itself. These look up whatever node (if any) already exists at
    // (x,y,z) and test that node instead.
    bool isSourceAt(const int x, const int y, const int z) const {
      const Node* m = _nodes.get(x, y, z);
      return m && isSource(m);
    }
    bool isTargetAt(const int x, const int y, const int z) const {
      const Node* m = _nodes.get(x, y, z);
      return m && isTarget(m);
    }
    const Geom::Rect* pinShapeAt(const int x, const int y, const int z) const
    {
      for (const auto* m : {&_sourceshapes, &_targetshapes}) {
        auto it = m->find(z);
        if (it == m->end()) continue;
        for (const auto& r : it->second) {
          if (x >= r.xmin() && x <= r.xmax() && y >= r.ymin() && y <= r.ymax()) return &r;
        }
      }
      return nullptr;
    }
    // A shape that already touches the pin has no spacing to it left to
    // protect: the pin is up against it whatever the via does. So when the via
    // is landing on a pin, such a shape is judged on overlap alone -- the pad
    // may sit beside it, but must not run into it, which would be a short.
    // Returns true if this obstacle should stop the via.
    // The pin to compare against is the one on the pad's OWN layer, not the one
    // under the node being expanded: a via landing on a pin from the layer above
    // is evaluated from a node that has no pin beneath it, and that is exactly
    // the case this rule has to cover.
    bool padBlocked(const Geom::Rect& shrunk, const Geom::Rect& pad, const int l,
                    const int x, const int y) const
    {
      const Geom::Rect* pin = _abutEscape ? pinShapeAt(x, y, l) : nullptr;
      if (!_abutEscape || !pin) return shrunk.overlaps(pad, true);
      // Ask the un-bloated geometry, not a shrunk-back copy of the bloated rect:
      // splitRects merges and splits as it builds _ltree, so un-bloating does not
      // land back on the drawn shape.
      const Geom::Rects& raw = rawNear(l, *pin);
      bool abutting = false, shorts = false;
      for (const auto& r : raw) {
        if (!r.overlaps(*pin, false)) continue;
        abutting = true;
        if (r.overlaps(pad, true)) { shorts = true; break; }
      }
      if (!abutting) return shrunk.overlaps(pad, true);
      ++_abutSeen;
      if (!shorts) ++_abutAllowed;
      return shorts;
    }
    static long long padPinOverlap(const Geom::Rect& pad, const Geom::Rect& pin)
    {
      const long long w = std::min(pad.xmax(), pin.xmax()) - std::max(pad.xmin(), pin.xmin());
      const long long h = std::min(pad.ymax(), pin.ymax()) - std::max(pad.ymin(), pin.ymin());
      return (w <= 0 || h <= 0) ? 0 : w * h;
    }
    void setexpand(Node* newn, const Node* parent) const;

    void constructVias(const std::map<int, DRC::ViaArray>* ndrvias = nullptr);
    void createSourceTargetNodes();
    // An escape point the search can neither leave nor be reached at. Needs the
    // Hanan grid, so it can only be asked after generateHananGrid().
    bool escapeUsable(const Node* n) const;
    bool pruneDeadEscapes();
    // Fingerprint of everything the search reads: the resolved obstacle set, the
    // entry points, and the flags that steer expansion. Needs the Hanan grid to
    // have been built, since that is what resolves _tobstacles.
    unsigned long long searchKey(const int pass) const;
    // Over-approximate reachability over the Hanan grid: true means "maybe",
    // false means the search provably cannot reach any target. Only the false
    // answer is acted on, so over-connecting is safe and under-connecting is not.
    bool escapesConnected() const;
    // HANAN_FAILWHERE=1: one FAILWHERE line per failed search, saying how far it got from its pins (see Router.cpp)
    void failWhere(const char* why, const int attempt) const;
    static const int REACH_VISIT_LIMIT = 20000;
    // Can the targets be boxed in? Asked once a forward search has spent PROBE_AFTER expansions: a walk back from the
    // targets, over the same segments as escapesConnected but changing layer only where a via is legal. True is conclusive
    // (the walk ran dry without meeting a source); false means it met one or gave up after PROBE_VIAS via checks.
    // HANAN_PROBE=0 turns it off, HANAN_PROBE=check asks but searches on, and reports a wrong answer.
    bool targetsBoxedIn() const;
    static const size_t PROBE_AFTER = 1000;
    static const int PROBE_VIAS = 4000;
    static const int GRID_PRUNE = 50;        // -gridprune's default, percent of the smallest pitch
    static const int COARSE_PITCH = 200;      // findSol's last pass, percent of the smallest pitch
    void buildSol(Geom::LayerRects& sol);
    int roundup(const int x) const
    {
      if (_precision <= 0) return x;
      auto r = x % _precision;
      return (r == 0) ? x : (x + _precision - r);
    }

    
  public:
    Router(const DRC::LayerInfo& lf);
    static int _precision;
    ~Router()
    {
      flushNodes();
      freeNodePool();
      _sources.clear();
      _targets.clear();
      ++_tgen;
      _vias.clear();
    }
    const int maxLayer() const { return _maxLayer; }
    const int minLayer() const { return _minLayer; }
    bool canViaUp(const int z) const
    { return z >= 0 && z < static_cast<int>(_aboveViaLayer.size()) && _aboveViaLayer[z] >= 0; }
    bool canViaDown(const int z) const
    { return z >= 0 && z < static_cast<int>(_belowViaLayer.size()) && _belowViaLayer[z] >= 0; }
    void setName(const std::string& n) { _name = n; }
    const std::string& name() const { return _name; }
    void setusepinwidth(const bool u) { _usepinwidth = u; }
    // use patternLowerBound for patternRoute ranking; set per module by net count
    void setWidePatternBound(const bool b) { _useWidePatternBound = b; }
    bool useWidePatternBound() const { return _useWidePatternBound; }

    int widthx(const int z) const { return (_ndrwidthx[z] != INT_MAX ? _ndrwidthx[z] : _widthx[z]); }
    int widthy(const int z) const { return (_ndrwidthy[z] != INT_MAX ? _ndrwidthy[z] : _widthy[z]); }
    int spacex(const int z) const { return (_ndrspacex[z] != INT_MAX ? _ndrspacex[z] : _spacex[z]); }
    int spacey(const int z) const { return (_ndrspacey[z] != INT_MAX ? _ndrspacey[z] : _spacey[z]); }
    // base (non-NDR) width/space, valid before any net's updatendr() runs.
    int baseWidthX(const int z) const { return (z >= 0 && z < static_cast<int>(_widthx.size())) ? _widthx[z] : 0; }
    int baseWidthY(const int z) const { return (z >= 0 && z < static_cast<int>(_widthy.size())) ? _widthy[z] : 0; }
    // {width, space} rules of a metal beside wide metal; empty for a cut layer or a metal without one
    const std::vector<std::pair<int, int>>& wideSpaces(const int z) const
    {
      static const std::vector<std::pair<int, int>> none;
      const auto& ls = _lf.layers();
      if (z < 0 || z >= static_cast<int>(ls.size()) || !ls[z]->isMetal()) return none;
      return static_cast<const DRC::MetalLayer*>(ls[z])->wideSpaces();
    }
    int drcSpaceX(const int z) const { return (z >= 0 && z < static_cast<int>(_drcspacex.size())) ? _drcspacex[z] : 0; }
    // whether cut layer a joins metal b, or cut layer b joins metal a
    bool viaJoins(const int a, const int b) const
    {
      auto joins = [&](const int m, const int v) {
        return m >= 0 && m < static_cast<int>(_aboveViaLayer.size()) && (_aboveViaLayer[m] == v || _belowViaLayer[m] == v);
      };
      return joins(a, b) || joins(b, a);
    }
    int drcSpaceY(const int z) const { return (z >= 0 && z < static_cast<int>(_drcspacey.size())) ? _drcspacey[z] : 0; }
    int baseSpaceX(const int z) const { return (z >= 0 && z < static_cast<int>(_spacex.size())) ? _spacex[z] : 0; }
    int baseSpaceY(const int z) const { return (z >= 0 && z < static_cast<int>(_spacey.size())) ? _spacey[z] : 0; }

    void clearSourceTargets() {
      _rawnear.clear();
      _cf.resetdirs();
      _sources.clear();
      _targets.clear();
      ++_tgen;
      _escapecells.clear();
      _sourceshapes.clear();
      _samenet.clear();
      _cf.clearRelaxZones();
      _psources.clear();
      _targetshapes.clear();
      _ptargets.clear();
      _endextnxmin.clear();
      _endextnymin.clear();
      _endextnxmax.clear();
      _endextnymax.clear();
      _sol = nullptr;
      flushNodes();
      _bbox = Geom::Rect();
      _preflayers.clear();
    }
    Geom::LayerRects findSol();
    // every shape of the net being routed, for closing same-net gaps below min spacing
    void setSameNetShapes(const Geom::LayerRects& s) { _samenet = s; }
    // The routed net's own existing cuts, per via layer (previous pairs of the
    // same net, its pins). Kept OUT of the obstacle tree: a new cut may sit
    // exactly on one of them (a stacked/shared via), but anywhere else it
    // still needs full cut spacing -- via.2 holds within a net too.
    void clearSameNetCuts() { _sameNetCuts.clear(); }
    void addSameNetCut(const int layer, const Geom::Rect& r) { _sameNetCuts[layer].push_back(r); }
    bool isViaLayerIndex(const int l) const {
      return std::find(_aboveViaLayer.begin(), _aboveViaLayer.end(), l) != _aboveViaLayer.end() ||
             std::find(_belowViaLayer.begin(), _belowViaLayer.end(), l) != _belowViaLayer.end();
    }
    bool cutClearOfSameNet(const int layer, const Geom::Rect& c) const;
    // Whether the most recent findSol() call actually found a solution --
    // check this instead of the returned shape list's emptiness, which is
    // also empty on a legitimate zero-length (already-coincident) solution.
    bool lastSolutionFound() const { return _lastSolFound; }
    long solLength() const { return _sollen; }
    void setMBox(const Geom::Rect& box) { _mbox = box; }
    void printSol() const;
    void plot() const;
    //void writeSTO() const;
    void clearObstacles(bool temp = false)
    {
      // _ltree's RTree2D entries hold a bound reference into the Rects vector
      // they were built from (see generateHananGrid(), which already clears
      // _ltree before _tobstacles for this reason) -- clear it first so no
      // entry is left referencing an already-cleared obstacle vector.
      _ltree.clear();
      if(temp) {
          _tobstacles.clear();
          _ptobstacles.clear();
          _ptobstaclesNoHole.clear();
          _seedXCoords.clear();
          _seedYCoords.clear();
          _corridorBands.clear();
      }
      else {
          _obstacles.clear();
          _pobstacles.clear();
      }
    }
    void addObstacles(const Geom::LayerRects& lr, const bool temp = false, const bool noCoverHoles = false);
    // Corridor seed lines are placed at fractions of a band (Net.cpp
    // seedCorridorGrid): arbitrary coordinates. Routes snap to grid lines, so
    // an off-grid seed became an off-manufacturing-grid wire (KLayout x.1b).
    int mfgGrid() const { return _lf.mfgGrid(); }
    int snapToMfg(const int v) const {
      const int g = _lf.mfgGrid();
      if (g <= 1) return v;
      return static_cast<int>(std::lround(static_cast<double>(v) / g)) * g;
    }
    void addSeedX(const int x) { _seedXCoords.insert(snapToMfg(x)); }
    void addSeedY(const int y) { _seedYCoords.insert(snapToMfg(y)); }
    void setCorridorBands(const Geom::Rects& b) { _corridorBands = b; }

    void addSourceTargetShapes(const Geom::Rect& r, const int z, const bool src);
    void addSourceShapes(const Geom::Rect& r, const int z) { addSourceTargetShapes(r, z, true); }
    void addTargetShapes(const Geom::Rect& r, const int z) { addSourceTargetShapes(r, z, false); }
    void addSourceTarget(const Geom::Rect& r, const int z, const bool src);
    const Via* isViaValid(const Node* n, const bool up) const;
    // How well a via candidate's pads lie along the wires they join. The pads in
    // this technology are ~3:1, so a pad turned across its wire buys nothing and
    // occupies the neighbouring track instead.
    int viaPadAlign(const Node* n, const bool up, const Via& v) const;

    struct PatWp { int x, y, z; bool via; };
    bool patternRun(const int x, const int y, const int z, const bool vert, const int to) const;
    typedef std::map<std::tuple<int,int,int,bool>, bool> ViaCache;
    bool patternVias(const int x, const int y, int zf, const int zt, std::vector<PatWp>& w, ViaCache& vc) const;
    CostType patternCost(const std::vector<PatWp>& w) const;
    bool patternRoute();
    std::vector<ViaEscapeAttempt> diagnoseViaEscape(const Node* n, const bool up) const;
    void updatendr(const bool usendr, const std::map<int, int>& ndrwidths,
        const std::map<int, int>& ndrspaces, const std::map<int, DRC::Direction>& ndrdirs,
        const std::set<int>& preflayers, const std::map<int, DRC::ViaArray>& ndrvias);
    void setModName(const std::string& n)
    {
      // obstacles differ from block to block, so nothing carries over
      if (n != _modname) { _failedSearches.clear(); _drainedSearches.clear(); _budgetSearches.clear(); _memoHits = 0; }
      _modname = n;
    }
    size_t memoHits() const { return _memoHits; }
    void setNetName(const std::string& n) { _netname = n; }
    void setuu(const int uu) { _uu = uu; }
    void allowDetour() { _bbox.expand(std::max(_bbox.width(), _bbox.height()) * 10); }
    void writeLEF(const std::string& prefix="DEBUG", const Geom::LayerRects* sol = nullptr) const;
    void setEnableDebug(const bool b) { _debugplot = b; }
    bool debug() const { return _debugplot; }
    void setReorderPasses(const int n) { _reorderPasses = n; }
    int reorderPasses() const { return _reorderPasses; }
    void setRipupRounds(const int n) { _ripupRounds = n; }
    int ripupRounds() const { return _ripupRounds; }
    // A* node-expansion budget per search stage. Searches that fail burn the whole
    // budget, so the cap trades runtime against nets the search would have closed
    // had it been allowed to keep going.
    void setMaxExpansions(const size_t n) { _maxExpansions = n; }
    size_t maxExpansions() const { return _maxExpansions; }
    // Wall-clock deadline for the whole run (-deadline seconds): past it every
    // search stops where it is and the reorder passes end, so a block that cannot
    // be finished in time still ends, with the nets it left open reported open.
    static long long nowNs() {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void setDeadlineIn(const double seconds) {
      _deadlineNs = seconds > 0 ? nowNs() + static_cast<long long>(seconds * 1e9) : 0;
    }
    void setDeadlineNs(const long long ns) { _deadlineNs = ns; }
    long long deadlineNs() const { return _deadlineNs; }
    bool pastDeadline() const { return _deadlineNs > 0 && nowNs() >= _deadlineNs; }
    void resetModuleExpansions() { _moduleExpansions = 0; }
    void addModuleExpansions(const size_t n) { _moduleExpansions += n; }
    size_t moduleExpansions() const { return _moduleExpansions; }
    // A reorder pass costs about what the block's first routing attempt cost, so
    // a block that is already expensive cannot afford ten of them. Scale the
    // pass count by measured search work rather than wall time, so the result
    // stays reproducible. 0 disables the cap.
    void setReorderBudget(const long long n) { _reorderBudget = n; }
    long long reorderBudget() const { return _reorderBudget; }
    static const int MIN_REORDER_PASSES = 2;
    // Reorder passes in a row that fail to improve on the best before giving up.
    static const int REORDER_STALE_LIMIT = 2;
    int effectiveReorderPasses(const size_t baseExpansions) const
    {
      if (_reorderBudget <= 0 || baseExpansions == 0) return _reorderPasses;
      const long long n = _reorderBudget / static_cast<long long>(baseExpansions);
      if (n >= _reorderPasses) return _reorderPasses;
      return static_cast<int>(std::max<long long>(MIN_REORDER_PASSES, n));
    }
    // Escape-point thinning radius, as a multiple of the layer's wire pitch.
    // 0 disables it and every candidate point becomes a search entry.
    void setEscapePitchMul(const int n) { _escapePitchMul = n; }
    int escapePitchMul() const { return _escapePitchMul; }
    // Whole attempts a net may go through without routing any wire before it is
    // retired from the reorder loop. 0 never retires.
    void setHopelessAfter(const int n) { _hopelessAfter = n < 0 ? 0 : n; }
    int hopelessAfter() const { return _hopelessAfter; }
    void setGridPrune(const int p) { _gridprune = p; }
    int gridPrune() const { return _gridprune; }
    void setFineGrid(const bool b) { _fineGrid = b; }
    void setTrialSearch(const bool b) { _trialSearch = b; }
    void setFullGridRetry(const bool b) { _fullGridRetry = b; }
    bool fullGridRetry() const { return _fullGridRetry; }
    void setAbutEscape(const bool b) { _abutEscape = b; }
    bool abutEscape() const { return _abutEscape; }
    size_t abutSeen() const { return _abutSeen; }
    size_t abutAllowed() const { return _abutAllowed; }
    void setSatFirst(const bool b) { _satFirst = b; }
    bool satFirst() const { return _satFirst; }
    void setViaAlign(const bool b) { _viaAlign = b; }
    void setPadHaloLines(const bool b) { _padHaloLines = b; }
    void setViaCostPitches(const double p) { if (p > 0) _cf.setViaPitches(p, _lf); }
    void setViaCostFromResistance() { _cf.setViaFromResistance(_lf); }
    long long minArea(const int z) const
    { return (static_cast<unsigned>(z) < _minarea.size()) ? _minarea[z] : 0; }
    // the length a run of this layer's width needs to enclose its minimum area
    int minLength(const int z, const bool vert) const
    {
      const long long a = minArea(z);
      const int w = vert ? widthy(z) : widthx(z);
      return (a <= 0 || w <= 0) ? 0 : static_cast<int>((a + w - 1) / w);
    }
    bool padClear(const int z, const Geom::Rect& p) const;
    bool cutsClearOfNet(const Via& v) const;
    // a via here to zto would sit within cut spacing of one this path already drew on that via layer
    bool viaCrowdsPath(const Node* n, const int zto) const;
    static const int PATH_VIA_DEPTH = 6;
    bool patternViasCrowd(const std::vector<PatWp>& w) const;
    void fillSameNetGaps(Geom::LayerRects& sol) const;
    bool applyMinArea(Geom::Rect& r, const int z, const bool vert) const;
    bool extendToLength(Geom::Rect& r, const int z, const bool vert, const int need) const;
    void enforceMinAreaShapes(Geom::LayerRects& sol) const;   // standalone pads grown to the minimum area
    bool centrelineClear(const int z, const Geom::Rect& seg) const;
    void setAdmissibleBound(const bool b) { _admissibleAlways = b; }
    void setNoPattern(const bool b) { _noPattern = b; }
    void setSoftWires(const bool b) { _softWires = b; }
    void setGuideLayers(const bool b) { _guideLayers = b; }
    void setHardSymmetry(const bool b) { _hardSym = b; }
    bool hardSymmetry() const { return _hardSym; }
    bool guideLayers() const { return _guideLayers; }
    bool softWires() const { return _softWires; }
    void setSatPoint(const bool b) { _satPoint = b; }
    void setReserveExcluded(const bool b) { _reserveExcluded = b; }
    void setViaRotate(const bool b) { _viaRotate = b; }
    bool viaRotate() const { return _viaRotate; }
    bool reserveExcluded() const { return _reserveExcluded; }
    bool satPoint() const { return _satPoint; }
    // (pad on z, pad on the other layer) of every via template leaving z, centred on the origin
    std::vector<std::pair<Geom::Rect, Geom::Rect>> viaPadPairs(const int z, const bool up) const
    {
      std::vector<std::pair<Geom::Rect, Geom::Rect>> out;
      const auto& vs = up ? _upVias : _dnVias;
      if (z < 0 || z >= static_cast<int>(vs.size())) return out;
      for (const auto& v : vs[z]) out.emplace_back(up ? v->lpad() : v->upad(), up ? v->upad() : v->lpad());
      return out;
    }
    bool noPattern() const { return _noPattern; }
    void setSeedCorridor(const bool b) { _seedCorridor = b; }
    bool padHaloLines() const { return _padHaloLines; }
    bool admissibleBound() const { return _admissibleAlways; }
    bool seedCorridor() const { return _seedCorridor; }
    bool viaAlign() const { return _viaAlign; }
    void setPruneEscapes(const bool b) { _pruneEscapes = b; }
    bool pruneEscapes() const { return _pruneEscapes; }
    // A pin split into many polygons does not need an escape on every one: the
    // ones nearest the other terminal are the ones a route would use, and the
    // rest just add Hanan lines. 0 seeds them all.
    void setMaxSeedPolys(const int n) { _maxSeedPolys = n; }
    int maxSeedPolys() const { return _maxSeedPolys; }
    void setSeedPolysAlways(const bool b) { _seedPolysAlways = b; }
    bool seedPolysAlways() const { return _seedPolysAlways; }
    // Two escape points closer together than one wire pitch are interchangeable:
    // no wire can use them as distinct tracks, yet each contributes its own pair
    // of Hanan lines. This is the cell size within which the second one is
    // redundant. 0 means keep everything, except for a net with a symmetric
    // partner: from off-centre escapes the partner can mirror less of it.
    int escapeCellSize(const int z) const
    {
      const int mul = _fineGrid ? std::max(1, _escapePitchMul) : _escapePitchMul;
      if (mul <= 0) return 0;
      const int w = std::max(baseWidthX(z), baseWidthY(z));
      const int sp = std::max(baseSpaceX(z), baseSpaceY(z));
      return (w + sp > 0) ? (mul * (w + sp)) : 0;
    }
    void setCornerEscape(const bool b) { _cornerEscape = b; }
    bool cornerEscape() const { return _cornerEscape; }
    void setRelaxViaEscape(const bool b) { _relaxViaEscape = b; }
    bool relaxViaEscape() const { return _relaxViaEscape; }
    void setDumpOpenNets(const bool b) { _dumpOpenNets = b; }
    bool dumpOpenNets() const { return _dumpOpenNets; }
    static const int RSMT_RELAX_AFTER_PASS = 3;
    void setRSMTCorridor(const bool b) { _rsmtcorridor = b; }
    bool rsmtCorridor() const { return _rsmtcorridor; }
    // A net still open by this attempt gets an escape on every one of its pin
    // polygons, not just the nearest ones.
    static const int SEED_ALL_POLYS_FROM_ATTEMPT = 3;
    static const int TRACE_SAMENET_FROM_ATTEMPT = 3;
    static const int BOUNDARY_ESCAPE_FROM_ATTEMPT = 3;
    static const int LAST_MODE_FROM_ATTEMPT = 3;     // the latest of the three above
    void setAttemptNo(const int n) { _attemptno = n; }
    int attemptNo() const { return _attemptno; }
    static bool seedAllPolysAt(const int n) { return n >= SEED_ALL_POLYS_FROM_ATTEMPT; }
    bool limitSeedPolys() const
    { return _maxSeedPolys > 0 && (_seedPolysAlways || !seedAllPolysAt(_attemptno)); }
    static bool traceSameNetObstaclesAt(const int n) { return n >= TRACE_SAMENET_FROM_ATTEMPT; }
    bool traceSameNetObstacles() const { return traceSameNetObstaclesAt(_attemptno); }
    static bool boundaryEscapeAt(const int n) { return n >= BOUNDARY_ESCAPE_FROM_ATTEMPT; }
    bool boundaryEscape() const { return boundaryEscapeAt(_attemptno); }
    static int attemptMode(const int n)
    { return (traceSameNetObstaclesAt(n) ? 1 : 0) | (boundaryEscapeAt(n) ? 2 : 0)
           | (seedAllPolysAt(n) ? 4 : 0); }
    static std::string attemptModeName(const int n)
    {
      return std::string(traceSameNetObstaclesAt(n) ? "same-net-tracing=on" : "same-net-tracing=off")
           + (boundaryEscapeAt(n) ? " boundary-escapes=on" : " boundary-escapes=off")
           + (seedAllPolysAt(n) ? " seed-all-polys=on" : " seed-all-polys=off");
    }
    void setThreads(const int n) { _threads = n; }
    int threads() const { return _threads; }
    const DRC::LayerInfo& layerInfo() const { return _lf; }

    // Symmetry guide. setGuide installs the mirrored partner route; weight scales
    // the per-node deviation penalty (0 or empty guide disables it). guideDeviation
    // returns the Manhattan distance from (x,y,z) to the nearest guide shape on the
    // same layer (falling back to any layer). baseUnitCost is the cheapest per-DBU
    // wire cost, used by the caller to scale the weight into cost units.
    // pitch > 0 switches evalFCost's guide term to per-unit-length mode (see there).
    void setGuide(const Geom::LayerRects& g, const CostType weight, const int pitch = 0);
    // per-net extra cost (see _netCapExtra); an empty capExtra and a zero weight turn it off
    void setNetExtraCost(const std::vector<CostType>& capExtra, const std::vector<Geom::Rects>& full,
                         const std::vector<Geom::Rects>& half, const CostType weight)
    {
      _netCapExtra = capExtra; _zoneFull = full; _zoneHalf = half; _zoneWeight = weight;
      _hasNetExtra = !capExtra.empty() || weight > 0;
    }
    void clearNetExtraCost()
    {
      _netCapExtra.clear(); _zoneFull.clear(); _zoneHalf.clear(); _zoneWeight = 0; _hasNetExtra = false;
      _zoneXCoords.clear(); _zoneYCoords.clear();
    }
    void addZoneLineX(const int x) { _zoneXCoords.insert(snapToMfg(x)); }
    void addZoneLineY(const int y) { _zoneYCoords.insert(snapToMfg(y)); }
    double unitC(const int z) const;     // aF/um of layer z (layers.json UnitC), 0 where not given
    // a metal's cost per unit length before any net's NDR touches it: its UnitR, as CostFn sets it
    CostType baseRate(const int z) const;
    int topMetalLayer() const { return _cf.topRoutingLayer(); }
    void clearGuide() { _guide.clear(); _guideByLayer.clear(); _guideAll.clear(); _guideWeight = 0; _guidePitch = 0; _hasGuide = false; }
    bool hasGuide() const { return _hasGuide; }
    CostType guideDeviation(const int x, const int y, const int z) const;
    CostType baseUnitCost() const;
};

}
#endif
