#pragma once

#include <agv_nav_geometry/polygon.h>
#include <agv_nav_generic/serialization.h>

namespace boost {
  namespace serialization {
    class access;
    // --------------------------------- Polygon ----------------------------
    template<typename Archive>
      void serialize(Archive& ar, agv_nav_geometry::Polygon& p, const unsigned version) {
      ar & p.points;
    }
    /* template<typename Archive> */
    /*   void save(Archive& ar, const agv_nav_geometry::Polygon& obj, const unsigned version) { */
    /*   ar << obj.points; */
    /* } */
    
    /* template<typename Archive> */
    /*   void load(Archive& ar, agv_nav_geometry::Polygon& obj, const unsigned version) { */
    /*   ar >> obj.points; */
    /* } */
  }
}


