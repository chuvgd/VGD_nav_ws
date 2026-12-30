#ifndef PB2025_SENTRY_BEHAVIOR__TOOLS__VISION_STRING_HPP_
#define PB2025_SENTRY_BEHAVIOR__TOOLS__VISION_STRING_HPP_

#include <cmath>
#include <locale>
#include <sstream>
#include <string>

namespace pb2025_sentry_behavior
{
// x,y,flag,id. The ID may be textual and is unused by both nodes.
inline bool parseVisionString(const std::string & data, double & x, double & y, bool & detected)
{
  std::istringstream input(data);
  input.imbue(std::locale::classic());
  double flag;
  char a, b, c;
  std::string id;
  if (
    !(input >> x >> a >> y >> b >> flag >> c >> id) || a != ',' || b != ',' || c != ',' ||
    id.find(',') != std::string::npos || !(input >> std::ws).eof() || !std::isfinite(x) ||
    !std::isfinite(y) || (flag != 0.0 && flag != 1.0)) {
    return false;
  }
  detected = flag == 1.0;
  return true;
}
}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__TOOLS__VISION_STRING_HPP_
