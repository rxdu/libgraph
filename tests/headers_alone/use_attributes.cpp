// attributes.hpp as the only include
#include "graph/attributes.hpp"

int UseAttributesAlone() {
  xmotion::AttributeMap attributes;
  attributes.SetAttribute("count", 3);
  attributes.SetAttribute("name", "three");
  return attributes.GetAttribute<int>("count") +
         static_cast<int>(attributes.GetAttribute<std::string>("name").size());
}
