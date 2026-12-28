#include <sstream>
#include "nlohmann/json.hpp"
#include "Util.h"
#include "Placement.h"
#include <cmath>
#include <sys/stat.h>

namespace Placement {
using json = nlohmann::json;
using ordered_json = nlohmann::ordered_json;
const auto& npos = std::string::npos;

Netlist::Netlist(const std::string& plfile, const::std::string& leffile, const DRC::LayerInfo& lf, const int uu, const std::string& ndrfile, const std::string& ildir) : _uu(uu), _lf(lf), _valid{1}
{
  if (plfile.empty()) {
    CERR<< "missing placement file" <<std::endl;
    _valid = 0;
    return;
  }
  std::ifstream ifs(plfile);
  if (!ifs) {
    CERR << "unable to open placement file " << plfile <<std::endl;
    _valid = 0;
    return;
  }
  ordered_json oj;
  try {
    oj = json::parse(ifs);
  } catch (const std::exception& e) {
    CERR << e.what() << std::endl;
    _valid = 0;
    return;
  }
  ifs.close();
  auto it = oj.find("global_signals");
  std::vector<std::string> globalNets;
  globalNets.reserve(8);
  if (it != oj.end()) {
    for (auto& l : *it) {
      auto act = l.find("actual");
      if (act != l.end()) {
        globalNets.push_back(*act);
      }
    }
  }
  it = oj.find("leaves");
  if (it != oj.end()) {
    for (auto& l : *it) {
      auto lname = l.find("concrete_name");
      if (lname == l.end()) continue;
      if (_modules.find(*lname) != _modules.end()) continue;
      auto aname = l.find("abstract_name");
      if (lname != l.end()) {
        auto modu = new Module(*lname, (aname != l.end() ? *aname : *lname), 1, _uu);
        COUT_AT(LogLevel::ELEMENT) << "adding leaf : " << *lname << std::endl;
        for (auto& g : globalNets) {
          auto p = modu->addPin(g);
          modu->addNet(g);
          modu->net(g)->addPin(p);
        }
        auto terms = l.find("terminals");
        if (terms != l.end()) {
          std::set<std::string> seenTerminals;
          for (auto& term : *terms) {
            auto nameit = term.find("name");
            if (nameit == term.end()) nameit = term.find("netName");
            if (nameit != term.end()) {
                const std::string tname = *nameit;
                if (!seenTerminals.insert(tname).second) {
                  CERR << "WARNING: leaf '" << *lname
                       << "' has duplicate terminal '" << tname
                       << "'; ignoring duplicate\n";
                  continue;
                }
                COUT_AT(LogLevel::ELEMENT) << tname << std::endl;
                auto p = modu->addPin(tname);
                modu->addNet(tname);
                modu->net(tname)->addPin(p);
            }
          }
        }
        _modules[modu->name()] = modu;
      }
    }
  }
  it = oj.find("modules");
  // ALIGN leaves global supplies out of a sub-module instance's fa_map: find which modules use each one
  std::map<std::string, std::set<std::string>> globalUse;
  if (it != oj.end() && !globalNets.empty()) {
    const std::set<std::string> gset(globalNets.begin(), globalNets.end());
    std::map<std::string, std::set<std::string>> children;
    for (auto& m : *it) {
      if (!m.contains("concrete_name") || !m.contains("instances")) continue;
      const std::string mn = m["concrete_name"];
      auto& use = globalUse[mn];
      for (auto& inst : m["instances"]) {
        if (inst.contains("concrete_template_name")) children[mn].insert(inst["concrete_template_name"].get<std::string>());
        if (!inst.contains("fa_map")) continue;
        for (auto& pm : inst["fa_map"]) {
          if (pm.contains("actual") && gset.count(pm["actual"].get<std::string>())) use.insert(pm["actual"].get<std::string>());
        }
      }
    }
    for (bool grew = true; grew; ) {
      grew = false;
      for (auto& c : children) {
        auto& use = globalUse[c.first];
        for (auto& ch : c.second) {
          auto u = globalUse.find(ch);
          if (u == globalUse.end()) continue;
          for (auto& g : u->second) grew |= use.insert(g).second;
        }
      }
    }
  }
  if (it != oj.end()) {
    for (auto& m : *it) {
      auto mname = m.find("concrete_name");
      if (mname != m.end()) {
        if (_modules.find(*mname) != _modules.end()) continue;
        auto aname = m.find("abstract_name");
        auto modu = new Module(*mname, (aname != m.end() ? *aname : *mname), 0, _uu);
        auto params = m.find("parameters");
        COUT_AT(LogLevel::NET) << "adding module : " << *mname << '\n';
        if (params != m.end()) {
          for (auto& p : *params) {
            modu->addPin(p);
            COUT_AT(LogLevel::ELEMENT) << p << '\n';
          }
        }
        for (auto& g : globalNets) {
          auto p = modu->addPin(g);
          modu->addNet(g);
          modu->net(g)->addPin(p);
        }
        auto bbox = m.find("bbox");
        if (bbox != m.end() && bbox->is_array() && bbox->size() >= 4) {
          const auto& b = (*bbox);
          modu->setBBox(Geom::Rect(b[0], b[1], b[2], b[3]));
        }
        auto insts = m.find("instances");
        if (insts != m.end()) {
          for (auto& inst : *insts) {
            auto iname = inst.find("instance_name");
            auto mname = inst.find("concrete_template_name");
            auto tritr = inst.find("transformation");
            auto tr = (tritr == inst.end() || !tritr->is_object()) ? Geom::Transform() :
              Geom::Transform(tritr->value("oX", 0), tritr->value("oY", 0), tritr->value("sX", 1), tritr->value("sY", 1)) ;
            Placement::Instance* instptr{nullptr};
            if (iname != inst.end() && mname != inst.end()) {
              instptr = modu->addInstance(*iname, *mname, tr);
              COUT_AT(LogLevel::ELEMENT) << *iname << ' ' << *mname << '\n';
            }
            if (instptr) {
              auto famap = inst.find("fa_map");
              if (famap != inst.end()) {
                for (auto& pm : *famap) {
                  auto itact = pm.find("actual");
                  auto itform = pm.find("formal");
                  if (itact == pm.end() || itform == pm.end()) {
                    CERR << "fa_map entry missing actual/formal for instance " << instptr->name() << std::endl;
                    continue;
                  }
                  const Net* n = &(modu->addNet(*itact));
                  COUT_AT(LogLevel::ELEMENT) << "net : " << *itact << '\n';
                  COUT_AT(LogLevel::ELEMENT) << "pin : " << *itform << '\n';
                  modu->addTmpPin(n, instptr, *itform);
                }
              }
              auto gu = globalUse.find(*mname);
              if (gu != globalUse.end()) {
                for (auto& g : gu->second) {
                  bool mapped = false;
                  if (famap != inst.end()) {
                    for (auto& pm : *famap) mapped |= (pm.value("formal", "") == g);
                  }
                  if (mapped) continue;
                  const Net* n = &(modu->addNet(g));
                  modu->addTmpPin(n, instptr, g);
                }
              }
            } else {
              COUT << "instptr nullptr\n";
            }
          }
        }
        _modules[modu->name()] = modu;
      }
    }
  }
  if (!ildir.empty()) {
    for (auto& it : _modules) {
      std::string modlef{ildir + it.first + "_interim_hier.lef"};
      // Existence check only -- loadLEF() opens the file itself, so avoid
      // opening it twice (once here just to probe, once inside loadLEF).
      struct stat st;
      if (stat(modlef.c_str(), &st) == 0) {
        loadLEF(modlef, lf);
        if (_loadedMacros.find(it.first) != _loadedMacros.end()) {
          it.second->setLeaf();
        }
      }
    }
  }
  loadLEF(leffile, lf);
  _loadedMacros.clear();
  build();
  readNDR(ndrfile, lf);
}


Netlist::~Netlist()
{
  for (auto& m : _modules) delete m.second;
  _modules.clear();
}


void Netlist::build()
{
  for (auto& m : _modules) {
    for (auto& inst : m.second->instances()) {
      auto it = _modules.find(inst->moduleName());
      if (it != _modules.end()) {
        inst->setModule(it->second);
      } else {
        CERR << "ERROR: module '" << m.second->name()
             << "' instance '" << inst->name()
             << "' references unknown template '" << inst->moduleName()
             << "'; cannot route\n";
        _valid = 0;
      }
    }
  }
  // Validate fa_map formal names against the resolved template's declared pins.
  for (auto& m : _modules) {
    for (auto& kv : m.second->_tmpnetpins) {
      for (auto& instpin : kv.second) {
        Instance* inst    = instpin.first;
        const std::string& formal = instpin.second;
        const Module* tmpl = inst->module();
        if (tmpl && tmpl->pins().find(formal) == tmpl->pins().end()) {
          CERR << "WARNING: module '" << m.second->name()
               << "' instance '" << inst->name()
               << "' (template '" << inst->moduleName()
               << "'): fa_map formal '" << formal
               << "' is not declared in the template; connection ignored\n";
        }
      }
    }
  }
  if (!_valid) {
    CERR << "ERROR: placement JSON has unresolvable templates;"
            " aborting before routing\n";
    return;
  }
  for (auto& m : _modules) m.second->build();
}


void Netlist::loadLEF(const std::string& leffile, const DRC::LayerInfo& lf)
{
  if (leffile.empty()) {
    CERR<< "missing leffile" <<std::endl;
    _valid = 0;
    return;
  }
  std::ifstream ifs(leffile);
  if (!ifs) {
    CERR << "unable to open leffile " << leffile <<std::endl;
    _valid = 0;
    return;
  }
  COUT_AT(LogLevel::NET) << "Reading LEF file " << leffile << '\n';
  std::string line;
  bool inMacro{false}, inPin{false}, inObs{false}, inPort{false}, inUnits{false};
  Module* curr_module{nullptr};
  Pin* curr_pin{nullptr};
  Port* curr_port{nullptr};
  std::string macroName, pinName;
  int layer{-1};
  double macroUnits{1.};
  double units = _uu;
  while (std::getline(ifs, line)) {
    std::string str;
    std::stringstream ss(line);
    if (line.find("MACRO ") != npos) {
      ss >> str >> macroName;
      COUT_AT(LogLevel::ELEMENT) << "macro " << macroName << '\n';
      if (_loadedMacros.find(macroName) != _loadedMacros.end()) {
        while (std::getline(ifs, line)) {
          if (line.find("END") != npos && line.find(macroName) != npos) break;
        }
        macroName.clear();
        continue;
      }
      auto it = _modules.find(macroName);
      if (it != _modules.end()) {
        curr_module =  it->second;
        COUT_AT(LogLevel::ELEMENT) << "loading macro " << macroName << '\n';
        _loadedMacros.insert(macroName);
      }
      inMacro = true;
      continue;
    }
    if (line.find("FOREIGN ") != npos) continue;
    if (line.find("END") != npos) {
      if (inUnits && line.find("UNITS") != npos) {
        inUnits = false;
      } else if (inPort) {
        inPort = false;
        if (curr_port && curr_pin) curr_pin->addPort(curr_port);
        curr_port = nullptr;
      } else if (inPin) {
        if (line.find(pinName) != npos) {
          inPin = false;
          curr_pin = nullptr;
          pinName.clear();
        }
      } else {
        if (inObs) {
          inObs = false;
          layer = -1;
        }
        if (inMacro && !macroName.empty() && line.find(macroName) != npos) {
          inMacro = false;
          curr_module = nullptr;
          macroName.clear();
          units = _uu;
        }
      }
      continue;
    }
    if (!inUnits && line.find("UNITS") != npos) {
      inUnits = true;
      COUT_AT(LogLevel::ELEMENT) << "in units\n";
      continue;
    }
    if (inMacro && curr_module) {
      if (line.find("SIZE") != npos) {
        double w{0.}, h{0.};
        ss >> str >> w >> str >> h;
        curr_module->setBBox(Geom::Rect(0, 0, round(w * units), round(h * units)));
      }
      if (line.find("PIN") != npos) {
        ss >> str >> pinName;
        curr_pin = curr_module->getPin(pinName);
        inPin = true;
        continue;
      }
    }
    if (inUnits && line.find("DATABASE") != npos) {
      ss >> str >> str >> str >> macroUnits;
      if (macroUnits > 0.) {
        units /= macroUnits;
      } else {
        CERR << "ignoring invalid DATABASE units : " << macroUnits << std::endl;
      }
      COUT_AT(LogLevel::ELEMENT) << "using scale : " << units << std::endl;
    }
    if (inPin && curr_pin && line.find("PORT") != npos) {
      inPort = true;
      curr_port = new Port();
      layer = -1;
      continue;
    }
    if (line.find("OBS") != npos) {
      inObs = true;
      continue;
    }
    if (inPort && curr_port) {
      if (line.find("LAYER") != npos) {
        ss >> str >> str;
        layer = lf.getLayerIndex(str);
        continue;
      }
      if (line.find("RECT") != npos) {
        double llx{0}, lly{0}, urx{0}, ury{0};
        ss >> str >> llx >> lly >> urx >> ury;
        if (layer >= 0) {
          curr_port->addRect(layer, Geom::Rect(round(llx * units), round(lly * units), round(urx * units), round(ury * units)));
        }
        continue;
      }
    }
    if (inObs && curr_module) {
      if (line.find("LAYER") != npos) {
        ss >> str >> str;
        layer = lf.getLayerIndex(str);
        if (str[0] != 'M' && str[0] != 'V') layer = -1;
        continue;
      }
      if (line.find("RECT") != npos) {
        double llx{0}, lly{0}, urx{0}, ury{0};
        ss >> str >> llx >> lly >> urx >> ury;
        if (layer >= 0) {
          curr_module->addObstacle(layer, Geom::Rect(round(llx * units), round(lly * units), round(urx * units), round(ury * units)));
        }
        continue;
      }
    }
  }
  COUT_AT(LogLevel::NET) << "units : " << units << '\n';
  ifs.close();
}

// A key the reader does not know would otherwise be dropped in silence. Keys that start with '_' are comments.
static void warnUnknownKeys(const ordered_json& o, const std::set<std::string>& known, const std::string& where,
    const std::map<std::string, std::string>& hints = {})
{
  if (!o.is_object()) return;
  for (auto& el : o.items()) {
    const std::string& k = el.key();
    if (known.count(k) || (!k.empty() && k[0] == '_')) continue;
    std::string hint;
    auto ih = hints.find(k);
    if (ih != hints.end()) hint = ih->second;
    else if (known.count(k + "s")) hint = "did you mean \"" + k + "s\"?";
    const std::string msg = "NDR WARNING " + where + " : unknown key \"" + k + "\" ignored" + (hint.empty() ? "" : " ; " + hint);
    COUT << msg << '\n';
    CERR << msg << '\n';
  }
}

static void checkNDRKeys(const ordered_json& m, const std::string& module)
{
  static const std::set<std::string> moduleKeys{"module", "widths", "spaces", "directions", "preferred_layers", "vias",
    "nets", "do_not_route", "clock_nets", "routing_order", "obstacles", "use_pin_width", "deviation_cost",
    "symmetric_nets", "self_symmetric_nets"};
  static const std::set<std::string> netKeys{"name", "widths", "spaces", "directions", "preferred_layers", "vias",
    "large_detour", "virtual_pins", "corridor_topology", "corridor_pitch", "corridor_guide_weight", "cap_critical",
    "cap_weight", "lengths", "avoid", "avoid_distance_um", "avoid_weight"};
  static const std::map<std::string, std::string> netHints{
    {"do_not_route", "list the net in the module's \"do_not_route\""},
    {"obstacles", "use the module's \"obstacles\" with a \"nets\" list"}};
  static const std::set<std::string> viaKeys{"WidthX", "WidthY", "SpaceX", "SpaceY", "NumX", "NumY"};
  auto vias = [&](const ordered_json& o, const std::string& where) {
    auto it = o.find("vias");
    if (it == o.end() || !it->is_object()) return;
    for (auto& v : it->items()) warnUnknownKeys(v.value(), viaKeys, where + " via " + v.key());
  };
  // each entry of a list of objects, named by its "name" where it has one
  auto entries = [&](const char* key, const std::set<std::string>& known, const std::string& what,
      const std::map<std::string, std::string>& hints, const bool withVias) {
    auto it = m.find(key);
    if (it == m.end() || !it->is_array()) return;
    for (auto& e : *it) {
      if (!e.is_object()) continue;
      auto in = e.find("name");
      const std::string where = module + " " + what + (in != e.end() && in->is_string() ? " " + in->get<std::string>() : "");
      warnUnknownKeys(e, known, where, hints);
      if (withVias) vias(e, where);
    }
  };
  warnUnknownKeys(m, moduleKeys, module);
  vias(m, module);
  entries("nets", netKeys, "net", netHints, true);
  entries("clock_nets", {"name", "driver"}, "clock net", {}, false);
  entries("obstacles", {"nets", "shapes"}, "obstacle", {}, false);
}

void Netlist::readNDR(const std::string& ndrfile, const DRC::LayerInfo& lf)
{
  if (!ndrfile.empty()) {
    std::ifstream ifs(ndrfile);
    if (!ifs) {
      CERR << "unable to open NDR file " << ndrfile <<std::endl;
      _valid = 0;
      return;
    }
    ordered_json oj;
    try {
      oj = json::parse(ifs);
    } catch (const std::exception& e) {
      CERR << e.what() << std::endl;
      _valid = 0;
      return;
    }
    for (auto& m : oj) {
      auto it = m.find("module");
      if (it != m.end()) {
        auto modit = _modules.find(*it);
        if (modit != _modules.end()) {
          checkNDRKeys(m, modit->second->name());
          const std::vector<std::string> wsd = {"widths", "spaces", "directions", "preferred_layers", "vias"};
          for (unsigned iwsd = 0; iwsd < wsd.size(); ++iwsd) {
            auto itwsd = m.find(wsd[iwsd]);
            if (itwsd != m.end()) {
              if (iwsd < 3) {
                for (auto& el : (*itwsd).items()) {
                  auto layer = lf.getLayerIndex(el.key());
                  if (layer >= 0 && ((iwsd < 2 && el.value().is_number()) || (iwsd == 2 && el.value().is_string()))) {
                    switch (iwsd) {
                      default:
                      case 0: modit->second->addNDRWidth(layer, std::round(static_cast<double>(el.value()) * _uu));
                              break;
                      case 1: modit->second->addNDRSpace(layer, std::round(static_cast<double>(el.value()) * _uu));
                              break;
                      case 2: modit->second->addNDRDir(layer, el.value());
                              break;
                    }
                  }
                }
              } else if (iwsd == 3) {
                for (auto& el : (*itwsd)) {
                  auto layer = lf.getLayerIndex(el);
                  modit->second->addPrefLayer(layer);
                }
              } else if (iwsd == 4) {
                for (auto& el : (*itwsd).items()) {
                  auto layer = lf.getLayerIndex(el.key());
                  auto &via = el.value();
                  if (layer >= 0) {
                    int wx{0}, wy{0}, sx{0}, sy{0}, nx{0}, ny{0};
                    auto itvia = via.find("WidthX");
                    if (itvia != via.end() && itvia->is_number()) wx = *itvia;
                    itvia = via.find("WidthY");
                    if (itvia != via.end() && itvia->is_number()) wy = *itvia;
                    itvia = via.find("SpaceX");
                    if (itvia != via.end() && itvia->is_number()) sx = *itvia;
                    itvia = via.find("SpaceY");
                    if (itvia != via.end() && itvia->is_number()) sy = *itvia;
                    itvia = via.find("NumX");
                    if (itvia != via.end() && itvia->is_number()) nx = *itvia;
                    itvia = via.find("NumY");
                    if (itvia != via.end() && itvia->is_number()) ny = *itvia;
                    modit->second->addNDRVia(layer, DRC::ViaArray(wx, wy, sx, sy, nx, ny));
                  }
                }
              }
            }
          }
          it = m.find("nets");
          if (it != m.end()) {
            for (auto& netiter : *it) {
              auto itnetname = netiter.find("name");
              if (itnetname != netiter.end()) {
                auto itdetour = netiter.find("large_detour");
                if (itdetour != netiter.end() && *itdetour == "allowed") {
                  modit->second->allowDetour(*itnetname);
                }
                for (unsigned iwsd = 0; iwsd < wsd.size(); ++iwsd) {
                  auto itwsd = netiter.find(wsd[iwsd]);
                  if (itwsd != netiter.end()) {
                    if (iwsd < 3) {
                      for (auto& el : (*itwsd).items()) {
                        auto layer = lf.getLayerIndex(el.key());
                        if (layer >= 0 && ((iwsd < 2 && el.value().is_number()) || (iwsd == 2 && el.value().is_string()))) {
                          switch (iwsd) {
                            default:
                            case 0: modit->second->addNDRWidth(layer, std::round(static_cast<double>(el.value()) * _uu), *itnetname);
                                    break;
                            case 1: modit->second->addNDRSpace(layer, std::round(static_cast<double>(el.value()) * _uu), *itnetname);
                                    break;
                            case 2: modit->second->addNDRDir(layer, el.value(), *itnetname);
                                    break;
                          }
                        }
                      }
                    } else if (iwsd == 3) {
                      modit->second->clearPrefLayer(*itnetname);
                      for (auto& el : (*itwsd)) {
                        auto layer = lf.getLayerIndex(el);
                        modit->second->addPrefLayer(layer, *itnetname);
                      }
                    } else if (iwsd == 4) {
                      for (auto& el : (*itwsd).items()) {
                        auto layer = lf.getLayerIndex(el.key());
                        auto &via = el.value();
                        if (layer >= 0) {
                          int wx{0}, wy{0}, sx{0}, sy{0}, nx{0}, ny{0};
                          auto itvia = via.find("WidthX");
                          if (itvia != via.end() && itvia->is_number()) wx = *itvia;
                          itvia = via.find("WidthY");
                          if (itvia != via.end() && itvia->is_number()) wy = *itvia;
                          itvia = via.find("SpaceX");
                          if (itvia != via.end() && itvia->is_number()) sx = *itvia;
                          itvia = via.find("SpaceY");
                          if (itvia != via.end() && itvia->is_number()) sy = *itvia;
                          itvia = via.find("NumX");
                          if (itvia != via.end() && itvia->is_number()) nx = *itvia;
                          itvia = via.find("NumY");
                          if (itvia != via.end() && itvia->is_number()) ny = *itvia;
                          modit->second->addNDRVia(layer, DRC::ViaArray(wx, wy, sx, sy, nx, ny), *itnetname);
                        }
                      }
                    }
                  }
                }
              }
              auto itvpin = netiter.find("virtual_pins");
              if (itvpin != netiter.end()) {
                for (auto& vp : *itvpin) {
                  Geom::LayerRects lr;
                  for (auto& l : vp.items()) {
                    auto layer = lf.getLayerIndex(l.key());
                    if (layer >= 0) {
                      for (auto& r : l.value()) {
                        if (r.size() == 4) lr[layer].emplace_back(std::round(static_cast<double>(r[0]) * _uu), std::round(static_cast<double>(r[1]) * _uu),
                            std::round(static_cast<double>(r[2]) * _uu), std::round(static_cast<double>(r[3]) * _uu));
                      }
                    }
                  }
                  if (!lr.empty()) {
                    modit->second->addVirtualPin(*itnetname, lr);
                  }
                }
              }
              // corridor_topology: [[x,y],...] in microns, overrides the Steiner tree
              auto ittopo = netiter.find("corridor_topology");
              if (ittopo != netiter.end()) {
                std::vector<std::pair<int, int>> pts;
                for (auto& p : *ittopo) {
                  if (p.size() == 2 && p[0].is_number() && p[1].is_number()) {
                    pts.emplace_back(std::lround(static_cast<double>(p[0]) * _uu),
                                      std::lround(static_cast<double>(p[1]) * _uu));
                  }
                }
                if (!pts.empty()) {
                  modit->second->addCorridorTopology(*itnetname, pts);
                }
              }
              // corridor_pitch: margin in layer pitches, this net only
              auto itpitch = netiter.find("corridor_pitch");
              if (itpitch != netiter.end() && itpitch->is_number()) {
                modit->second->setCorridorPitch(*itnetname, static_cast<int>(*itpitch));
              }
              auto itgw = netiter.find("corridor_guide_weight");
              if (itgw != netiter.end() && itgw->is_number()) {
                modit->second->setCorridorGuideWeight(*itnetname, static_cast<double>(*itgw));
              }
              // cap_critical / cap_weight: a per-layer capacitance cost for this net
              auto itcc = netiter.find("cap_critical");
              if (itcc != netiter.end() && itcc->is_boolean() && static_cast<bool>(*itcc)) {
                auto itcw = netiter.find("cap_weight");
                modit->second->setCapWeight(*itnetname,
                    (itcw != netiter.end() && itcw->is_number()) ? static_cast<double>(*itcw) : 1.0);
              }
              // lengths: [{"from": pin, "to": pin, "target": x, "tolerance": y}], placement units, checked after routing
              auto itlen = netiter.find("lengths");
              if (itlen != netiter.end() && itlen->is_array()) {
                for (auto& e : *itlen) {
                  auto str = [&](const char* k) {
                    auto i = e.find(k);
                    return (i != e.end() && i->is_string()) ? static_cast<std::string>(*i) : std::string();
                  };
                  const bool ok = e.is_object() && e.contains("target") && e["target"].is_number()
                                  && (!e.contains("tolerance") || e["tolerance"].is_number())
                                  && str("from").empty() == str("to").empty();
                  if (!ok) {
                    CERR << "lengths : net " << static_cast<std::string>(*itnetname) << " : an entry needs a number \"target\", and \"from\" and"
                         << " \"to\" together or neither; skipping " << e << '\n';
                    continue;
                  }
                  LengthRule r;
                  r.from = str("from");
                  r.to = str("to");
                  r.target = std::lround(static_cast<double>(e["target"]) * _uu);
                  r.tolerance = e.contains("tolerance") ? std::lround(static_cast<double>(e["tolerance"]) * _uu) : 0;
                  modit->second->addLengthRule(*itnetname, r);
                }
              }
              // avoid: aggressor nets as soft obstacles for this net
              auto itav = netiter.find("avoid");
              if (itav != netiter.end() && itav->is_array() && !itav->empty()) {
                std::vector<std::string> names;
                for (auto& a : *itav) if (a.is_string()) names.push_back(a);
                auto itad = netiter.find("avoid_distance_um");
                auto itaw = netiter.find("avoid_weight");
                const int dist = (itad != netiter.end() && itad->is_number())
                                 ? static_cast<int>(std::lround(static_cast<double>(*itad) * _uu)) : 0;
                const double w = (itaw != netiter.end() && itaw->is_number()) ? static_cast<double>(*itaw) : 1.0;
                modit->second->setAvoid(*itnetname, names, dist, w);
              }
            }
          }
          it = m.find("do_not_route");
          if (it != m.end()) {
            for (auto& netiter : *it) {
              modit->second->excludeNet(netiter);
            }
          }
          it = m.find("clock_nets");
          if (it != m.end()) {
            for (auto& netiter : *it) {
              auto itnetname = netiter.find("name");
              auto itdriver = netiter.find("driver");
              if (itnetname != netiter.end() && itdriver != netiter.end()) {
                modit->second->setClockDriver(*itnetname, *itdriver);
              }
            }
          }
          it = m.find("routing_order");
          if (it != m.end()) {
            for (auto& netiter : *it) {
              modit->second->addNetToOrder(netiter);
            }
          }
          it = m.find("obstacles");
          if (it != m.end()) {
            for (auto& obsiter : *it) {
              auto itnets = obsiter.find("nets");
              auto itshapes = obsiter.find("shapes");
              if (itshapes != obsiter.end()) {
                if (itnets == obsiter.end()) {
                  for (auto& l : (*itshapes).items()) {
                    auto layer = lf.getLayerIndex(l.key());
                    if (layer >= 0) {
                      for (auto& r : l.value()) {
                        if (r.size() == 4) {
                          if (verboseLog())
                            COUT << "Adding obstacle to module " << modit->second->name() << " layer : " << l.key() << " : [" << r[0] << ' ' << r[1] << ' ' << r[2] << ' ' << r[3] << "]\n";
                          modit->second->addObstacle(layer, Geom::Rect(std::round(static_cast<double>(r[0]) * _uu), std::round(static_cast<double>(r[1]) * _uu),
                                std::round(static_cast<double>(r[2]) * _uu), std::round(static_cast<double>(r[3]) * _uu))); 
                        }
                      }
                    }
                  }
                } else {
                  for (auto& n : *itnets) {
                    for (auto& l : (*itshapes).items()) {
                      auto layer = lf.getLayerIndex(l.key());
                      if (layer >= 0) {
                        for (auto& r : l.value()) {
                          if (r.size() == 4) modit->second->addNetObstacle(n, layer, Geom::Rect(std::round(static_cast<double>(r[0]) * _uu), std::round(static_cast<double>(r[1]) * _uu),
                                std::round(static_cast<double>(r[2]) * _uu), std::round(static_cast<double>(r[3]) * _uu)));
                        }
                      }
                    }
                  }
                }
              }
            }
          }
          it = m.find("use_pin_width");
          if (it != m.end()) {
            modit->second->setusepinwidth(static_cast<int>(*it));
          }
          it = m.find("deviation_cost");
          if (it != m.end() && it->is_number()) {
            modit->second->setDeviationCost(static_cast<double>(*it));
          }
          it = m.find("symmetric_nets");
          if (it != m.end()) {
            // each entry : ["net1", "net2"] or ["net1", "net2", {"V": x}|{"H": y}]
            for (auto& pr : *it) {
              if (!pr.is_array() || pr.size() < 2 || !pr[0].is_string() || !pr[1].is_string()) {
                CERR << "symmetric_nets : entry must be [\"net1\", \"net2\"] (with optional axis); skipping\n";
                continue;
              }
              int orient = 0, pos = 0;   // 0 = auto-detect axis
              if (pr.size() >= 3 && pr[2].is_object()) {
                auto av = pr[2].find("V");
                auto ah = pr[2].find("H");
                if (av != pr[2].end()) { orient = 1; pos = std::round(static_cast<double>(*av) * _uu); }
                else if (ah != pr[2].end()) { orient = 2; pos = std::round(static_cast<double>(*ah) * _uu); }
              }
              modit->second->addSymmetricPair(pr[0], pr[1], orient, pos);
            }
          }
          it = m.find("self_symmetric_nets");
          if (it != m.end()) {
            // each entry : ["net"] or ["net", {"V": x}|{"H": y}]
            for (auto& e : *it) {
              if (!e.is_array() || e.size() < 1 || !e[0].is_string()) {
                CERR << "self_symmetric_nets : entry must be [\"net\"] (with optional axis); skipping\n";
                continue;
              }
              int orient = 0;
              long pos2 = 0;   // twice the axis, DB units
              if (e.size() >= 2 && e[1].is_object()) {
                auto av = e[1].find("V");
                auto ah = e[1].find("H");
                if (av != e[1].end()) { orient = 1; pos2 = std::lround(2.0 * static_cast<double>(*av) * _uu); }
                else if (ah != e[1].end()) { orient = 2; pos2 = std::lround(2.0 * static_cast<double>(*ah) * _uu); }
              }
              modit->second->addSelfSymmetric(e[0], orient, pos2);
            }
          }
        }
      }
    }
  }
}

}
