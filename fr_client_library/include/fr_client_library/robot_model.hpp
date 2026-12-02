// Maps controller model strings (from GetSoftwareVersion) to fr_description model names.
#pragma once

#include <string_view>

namespace fr_client_library
{
struct ModelEntry
{
  const char * controller_model;
  const char * description_model;
};

inline constexpr ModelEntry kKnownModels[] = {
  {"FR3-V1-000(V5.0)", "fairino3_v5"},
  {"FR5-V1-001(V5.0)", "fairino5_v5"},
  {"FR10-V1-000(V5.0)", "fairino10_v5"},
  {"FR3-V1-001(V6.0)", "fairino3_v6"},
  {"FR5-V1-002(V6.0)", "fairino5_v6"},
  {"FR10-V1-001(V6.0)", "fairino10_v6"},
  {"FR16-V1-001(V6.0)", "fairino16_v6"},
  {"FR20-V1-001(V6.0)", "fairino20_v6"},
  {"FR30-V1-001(V6.0)", "fairino30_v6"},
  {"FRCustom(7)-V1-001(FR3-WML)", "fr3wml"},
  {"FRCustom(7)-V1-001(FR3-WMS)", "fr3wms"},
  {"FRCustom(8)-V1-001(FR5WM)", "fr5wm"},
  {"FRCustom(9)-V1-001(FR3MT)", "fairino3_mt_v6"},
};

// Returns nullptr if the model has no kinematics mapping in fr_description.
constexpr const char * descriptionModelFor(std::string_view controller_model)
{
  for (const auto & e : kKnownModels) {
    if (controller_model == e.controller_model) {
      return e.description_model;
    }
  }
  return nullptr;
}

}  // namespace fr_client_library
