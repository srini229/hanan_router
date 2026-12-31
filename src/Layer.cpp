#include "Layer.h"
#include "Util.h"
#include <fstream>
#include <iostream>

#include "nlohmann/json.hpp"

namespace DRC {

using json = nlohmann::json;
using ordered_json = nlohmann::ordered_json;
LayerInfo::LayerInfo(const std::string& ljfile, const int uu) : _sbottom{nullptr}, _stop{nullptr},
 _cbottom{nullptr}, _ctop{nullptr}, _pbottom{nullptr}, _ptop{nullptr}, _topMetal{0}, _populated{false}
{
  if (ljfile.empty()) {
    CERR<< "missing layers.json file" <<std::endl;
    return;
  }
  std::ifstream ifs(ljfile);
  if (!ifs) {
    CERR << "unable to open layers file " << ljfile <<std::endl;
    return;
  }
  ordered_json oj;
  try {
    oj = json::parse(ifs);
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
  }
  // Optional top-level manufacturing grid, in the same units as the layer
  // widths: grid lines the router invents itself (corridor seeds, drawn
  // corridor waypoints) are snapped onto it -- see Router::snapToMfg.
  if (oj.is_object() && oj.contains("ManufacturingGrid") && oj["ManufacturingGrid"].is_number()) {
    _mfgGrid = static_cast<int>(oj["ManufacturingGrid"]);
  }
  auto itAbs = oj.find("Abstraction");
  if (itAbs != oj.end()) {
    for (auto& l : *itAbs) {
      auto it = l.find("Layer");
      if (it != l.end()) {
        std::string name = *it;
        it = l.find("Stack");
        if (it == l.end()) {
          //it = l.find("GdsLayerNo");
          //int gdsNo = (it != l.end()) ? static_cast<int>(*it) : -1;
          it = l.find("UnitR");
          float mur(0), lr(0), ur(0);
          if (it != l.end() && it->is_object()) {
            try {
              mur = it->value("Mean", 0.f);
              lr = it->value("L_3Sigma", 0.f);
              ur = it->value("U_3Sigma", 0.f);
            } catch (const std::exception& e) {
              CERR << "invalid UnitR field for layer " << name << ": " << e.what() << std::endl;
            }
          }
          it = l.find("Pitch");
          MetalLayer* mlayer(nullptr);
          if (it != l.end() && it->is_number()) {
            mlayer = new MetalLayer(name, mur, lr, ur);
            COUT_AT(LogLevel::ELEMENT) << "layer resistance : " << name << ' ' << mur << ' ' << lr << ' ' << ur << std::endl;
            mlayer->setPitch(static_cast<int>(*it));
          }
          if (mlayer != nullptr) {
            it = l.find("Width");
            if (it != l.end() && it->is_number()) mlayer->setWidth(static_cast<int>(*it) * uu);
            it = l.find("MinSpacing");
            if (it != l.end() && it->is_number()) mlayer->setMinSpace(static_cast<int>(*it) * uu);
            it = l.find("WideSpacing");    // [{"Width": w, "Space": s}, ...]
            if (it != l.end() && it->is_array()) {
              for (auto& ws : *it) {
                const int w = ws.is_object() ? ws.value("Width", 0) : 0, s = ws.is_object() ? ws.value("Space", 0) : 0;
                if (w > 0 && s > 0) mlayer->addWideSpace(w * uu, s * uu);
                else CERR << "layer " << name << " : WideSpacing entry without a Width and a Space ignored\n";
              }
            }
            for (const char* key : {"minArea", "min_area", "MinArea"}) {   // um^2
              it = l.find(key);
              if (it != l.end() && it->is_number()) mlayer->setMinArea(static_cast<long long>(static_cast<double>(*it) * uu * uu));
            }
            it = l.find("UnitC");     // aF/um, a number or {"Mean": ...} like UnitR
            if (it != l.end()) {
              if (it->is_number()) mlayer->setUnitC(static_cast<double>(*it));
              else if (it->is_object()) mlayer->setUnitC(it->value("Mean", 0.0));
            }
            it = l.find("MinL");
            if (it != l.end() && it->is_number()) mlayer->setMinL(static_cast<int>(*it) * uu);
            it = l.find("MaxL");
            if (it != l.end() && it->is_number()) mlayer->setMaxL(static_cast<int>(*it) * uu);
            it = l.find("EndToEnd");
            if (it != l.end() && it->is_number()) mlayer->setE2E(static_cast<int>(*it) * uu);
            it = l.find("Offset");
            if (it != l.end() && it->is_number()) mlayer->setOffset(static_cast<int>(*it) * uu);
            it = l.find("Direction");
            if (it != l.end() && it->is_string()) mlayer->setDirection(*it == "H" ? 0 : (*it == "V" ? 1 : 2));
            _mlayers.push_back(mlayer);
            _mlayerNameMap[name] = mlayer;
          }
        }
      }
    }
    for (auto& l : *itAbs) {
      auto it = l.find("Layer");
      if (it != l.end()) {
        std::string name = *it;
        it = l.find("Stack");
        if (it != l.end()) {
          MetalLayer* layer1(nullptr), *layer2(nullptr);
          if ((*it).is_array()) {
            for (auto i : {0,1}) {
              std::string l = (*it)[i].is_string() ? static_cast<std::string>((*it)[i]) : "";
              if (!l.empty()) {
                auto itm = _mlayerNameMap.find(l);
                if (itm != _mlayerNameMap.end()) {
                  if (i == 0) {
                    layer1 = itm->second;
                  } else {
                    layer2 = itm->second;
                  }
                }
              }
            }
          }
          if (layer1 != nullptr || layer2 != nullptr) {
            //it = l.find("GdsLayerNo");
            //int gdsNo = (it != l.end()) ? static_cast<int>(*it) : -1;
            it = l.find("R");
            float mur(0), lr(0), ur(0);
            if (it != l.end() && it->is_object()) {
              try {
                mur = it->value("Mean", 0.f);
                lr = it->value("L_3Sigma", 0.f);
                ur = it->value("U_3Sigma", 0.f);
              } catch (const std::exception& e) {
                CERR << "invalid R field for via layer " << name << ": " << e.what() << std::endl;
              }
            }
            ViaLayer* vlayer = new ViaLayer(name, mur, lr, ur);
            vlayer->setLayerPair(layer1, layer2);
            int x(0), y(0);
            it = l.find("WidthX");
            if (it != l.end() && it->is_number()) x = static_cast<int>(*it) * uu;
            it = l.find("WidthY");
            if (it != l.end() && it->is_number()) y = static_cast<int>(*it) * uu;
            vlayer->setWidth(x, y);
            x = y = 0;
            it = l.find("SpaceX");
            if (it != l.end() && it->is_number()) x = static_cast<int>(*it) * uu;
            it = l.find("SpaceY");
            if (it != l.end() && it->is_number()) y = static_cast<int>(*it) * uu;
            vlayer->setSpace(x, y);
            x = y = 0;
            it = l.find("VencA_L");
            if (it != l.end() && it->is_number()) x = static_cast<int>(*it) * uu;
            it = l.find("VencP_L");
            if (it != l.end() && it->is_number()) y = static_cast<int>(*it) * uu;
            vlayer->setCoverL(x, y);
            x = y = 0;
            it = l.find("VencA_H");
            if (it != l.end() && it->is_number()) x = static_cast<int>(*it) * uu;
            it = l.find("VencP_H");
            if (it != l.end() && it->is_number()) y = static_cast<int>(*it) * uu;
            vlayer->setCoverU(x, y);
            x = y = 0;
            it = l.find("ViaCut");
            if (it != l.end()) {
              auto itv = it->find("Gen");
              if (itv != it->end() && *itv == "ViaArrayGenerator") {
                int wx{0}, wy{0}, sx{0}, sy{0}, nx{1}, ny{1};
                itv = it->find("WidthX");
                if (itv != it->end() && itv->is_number()) wx = static_cast<int>(*itv) * uu;
                itv = it->find("WidthY");
                if (itv != it->end() && itv->is_number()) wy = static_cast<int>(*itv) * uu;
                itv = it->find("SpaceX");
                if (itv != it->end() && itv->is_number()) sx = static_cast<int>(*itv) * uu;
                itv = it->find("SpaceY");
                if (itv != it->end() && itv->is_number()) sy = static_cast<int>(*itv) * uu;
                itv = it->find("NumX");
                if (itv != it->end() && itv->is_number()) nx = static_cast<int>(*itv);
                itv = it->find("NumY");
                if (itv != it->end() && itv->is_number()) ny = static_cast<int>(*itv);
                auto& va = vlayer->addViaArray(wx, wy, sx, sy, nx, ny);
                va._coverl[0] = vlayer->coverlx();
                va._coverl[1] = vlayer->coverly();
                va._coveru[0] = vlayer->coverux();
                va._coveru[1] = vlayer->coveruy();
              }
              if (itv != it->end() && *itv == "ViaArrayGenerators") {
                itv = it->find("Array");
                if (itv != it->end()) {
                  for (auto& itvg : *(itv)) {
                    int wx{0}, wy{0}, sx{0}, sy{0}, nx{1}, ny{1};
                    auto itva = itvg.find("WidthX");
                    if (itva != itvg.end() && itva->is_number()) wx = static_cast<int>(*itva) * uu;
                    itva = itvg.find("WidthY");
                    if (itva != itvg.end() && itva->is_number()) wy = static_cast<int>(*itva) * uu;
                    itva = itvg.find("SpaceX");
                    if (itva != itvg.end() && itva->is_number()) sx = static_cast<int>(*itva) * uu;
                    itva = itvg.find("SpaceY");
                    if (itva != itvg.end() && itva->is_number()) sy = static_cast<int>(*itva) * uu;
                    itva = itvg.find("NumX");
                    if (itva != itvg.end() && itva->is_number()) nx = static_cast<int>(*itva);
                    itva = itvg.find("NumY");
                    if (itva != itvg.end() && itva->is_number()) ny = static_cast<int>(*itva);
                    auto& va = vlayer->addViaArray(wx, wy, sx, sy, nx, ny);
                    auto itve = itvg.find("VencX_L");
                    x = (itve != itvg.end() && itve->is_number()) ? static_cast<int>(*itve) * uu : vlayer->coverlx();
                    itve = itvg.find("VencY_L");
                    y = (itve != itvg.end() && itve->is_number()) ? static_cast<int>(*itve) * uu : vlayer->coverly();
                    va._coverl[0] = x;
                    va._coverl[1] = y;
                    itve = itvg.find("VencX_H");
                    x = (itve != itvg.end() && itve->is_number()) ? static_cast<int>(*itve) * uu : vlayer->coverux();
                    itve = itvg.find("VencY_H");
                    y = (itve != itvg.end() && itve->is_number()) ? static_cast<int>(*itve) * uu : vlayer->coveruy();
                    va._coveru[0] = x;
                    va._coveru[1] = y;
                    //COUT << wx << ' ' << wy << ' ' << sx << ' ' << sy << ' ' << nx << ' ' << ny <<std::endl;
                  }
                }
              }
            }
            _vlayers.push_back(vlayer);
          }
        }
      }
    }
  }
  auto itd = oj.find("design_info");
  if (itd != oj.end()) {
    std::string layers[] = {"top_signal_routing_layer", "bottom_signal_routing_layer",
      "top_power_routing_layer", "bottom_power_grid_layer",
      "top_clock_routing_layer", "bottom_clock_routing_layer"};
    MetalLayer** mlayers[] = {&_stop, &_sbottom, &_ptop, &_pbottom, &_ctop, &_cbottom};
    for (unsigned i = 0; i < 6; ++i) {
      auto it = itd->find(layers[i]);
      if (it != itd->end()) {
        auto itm = _mlayerNameMap.find(*it);
        if (itm != _mlayerNameMap.end()) {
          *mlayers[i] = itm->second;
        }
      }
    }
  }
  _layers.insert(_layers.end(), _mlayers.begin(), _mlayers.end());
  _topMetal = (static_cast<int>(_layers.size()) - 1);
  _layers.insert(_layers.end(), _vlayers.begin(), _vlayers.end());
  for (unsigned i = 0; i < _layers.size(); ++i) {
    _layers[i]->setIndex(i);
    LAYER_NAMES.push_back(_layers[i]->name());
    _layerIndex[_layers[i]->name()] = static_cast<int>(i);
    COUT_AT(LogLevel::ELEMENT) << "layer : " << _layers[i]->name() << " index : " << i << '\n';
    if (_layers[i]->isVia()) {
      auto vl = static_cast<ViaLayer*>(_layers[i]);
      for (auto& it : vl->viaArray()) {
        COUT_AT(LogLevel::ELEMENT) << "\t va : " << it._sw._space.first << ' ' << it._sw._space.second << ' ' << it._nx << ' ' << it._ny << '\n';
      }
      COUT_AT(LogLevel::ELEMENT) << " cover : l: " << vl->coverlx() << ',' << vl->coverly() << " u: " << vl->coverux() << ',' << vl->coveruy() << '\n';
      //auto lp = vl->layers();
      //if (lp.first && lp.first->isVertical()) {
      //  vl->swapcover(false);
      //}
      //if (lp.second && lp.second->isVertical()) {
      //  vl->swapcover(true);
      //}
    }
  }
  COUT_AT(LogLevel::NET) << "top metal layer : " << LAYER_NAMES[_topMetal] << '\n';
  COUT_AT(LogLevel::NET) << "signal routing layers : " << (_sbottom? _sbottom->name() : "unsp") << " : " << (_stop ? _stop->name() : "unsp") << "\n";
  COUT_AT(LogLevel::NET) << "power  routing layers : " << (_pbottom? _pbottom->name() : "unsp") << " : " << (_ptop ? _ptop->name() : "unsp") << "\n";
  COUT_AT(LogLevel::NET) << "clock  routing layers : " << (_cbottom? _cbottom->name() : "unsp") << " : " << (_ctop ? _ctop->name() : "unsp") << "\n";
  _populated = true;
}

bool LayerInfo::setSignalTopLayer(const std::string& name)
{
  auto it = _mlayerNameMap.find(name);
  if (it == _mlayerNameMap.end()) return false;
  if (_sbottom && it->second->index() < _sbottom->index()) return false;
  _stop = it->second;
  return true;
}

LayerInfo::~LayerInfo()
{
  for (auto& v : _vlayers) delete v;
  for (auto& m : _mlayers) delete m;
}

};
