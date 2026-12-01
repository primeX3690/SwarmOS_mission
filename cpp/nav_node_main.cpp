// nav_node_main.cpp — line-protocol wrapper so Python/MAVLink code can drive the C++ navigator (brief point L).
// stdin lines:   V vx vz dt     |  G x z fix_type  |  L x z sigma  |  N (gps lost)  |  I 0/1 (internet)  |  R 0/1 (rtk)  |  Q
// stdout (after each V):  E x z MODE suspect
// Build:  g++ -O2 -std=c++17 cpp/nav_node_main.cpp -o nav_node   (add -DSWARMOS_MODE_CIVILIAN for civilian build)
#include <cstdio>
#include <cstdlib>
#include "nav_core.hpp"
int main(int argc, char** argv) {
  double x0 = argc > 2 ? std::atof(argv[1]) : 0.0;
  double z0 = argc > 2 ? std::atof(argv[2]) : 0.0;
  swarmos::NavNode n(x0, z0);
  std::printf("PROFILE %s MAXALT %.0f\n", swarmos::kProfile, swarmos::kMaxAltM); std::fflush(stdout);
  char c; double a, b, d; int i;
  while (std::scanf(" %c", &c) == 1) {
    if (c == 'Q') break;
    if (c == 'V') { if (std::scanf("%lf %lf %lf", &a, &b, &d) != 3) break; n.on_velocity(a, b, d);
      std::printf("E %.4f %.4f %s %d\n", n.x(), n.z(), swarmos::mode_name(n.mode()), n.guard.suspect ? 1 : 0); std::fflush(stdout); }
    else if (c == 'G') { if (std::scanf("%lf %lf %d", &a, &b, &i) != 3) break; n.on_gps(a, b, i); }
    else if (c == 'L') { if (std::scanf("%lf %lf %lf", &a, &b, &d) != 3) break; n.on_landmark(a, b, d); }
    else if (c == 'N') n.on_gps_lost();
    else if (c == 'I') { if (std::scanf("%d", &i) != 1) break; n.internet = i; }
    else if (c == 'R') { if (std::scanf("%d", &i) != 1) break; n.rtk = i; }
  }
  return 0;
}
