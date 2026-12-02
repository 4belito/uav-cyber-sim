// Persistent bridge: one ignition::msgs::Marker per stdin line -> Gazebo's /marker.
//
// `gz marker -m` does the same but starts a new process (and transport node) per
// marker: ~1.5 s and ~1.4 s of CPU each, too slow to animate markers live. This
// keeps one node open and forwards each line (protobuf text format, the same
// syntax `gz marker -m` takes) as a one-way request: Gazebo classic advertises
// `/marker` as Marker -> Empty, so there is no reply to wait for.
//
// Built on first use by `simulator/visualizer/gazebo/live_markers.py`; exits when
// its stdin closes.
#include <google/protobuf/text_format.h>

#include <ignition/msgs/marker.pb.h>
#include <ignition/transport/Node.hh>

#include <iostream>
#include <string>

int main() {
  ignition::transport::Node node;
  std::string line;
  bool failing = false;  // report a failure streak once, not every line
  while (std::getline(std::cin, line)) {
    if (line.empty()) continue;
    ignition::msgs::Marker req;
    if (!google::protobuf::TextFormat::ParseFromString(line, &req)) {
      std::cerr << "marker_bridge: unparsable marker: " << line << std::endl;
      continue;
    }
    // Fails while no Gazebo client advertises /marker yet (still starting).
    const bool ok = node.Request("/marker", req);
    if (!ok && !failing) {
      std::cerr << "marker_bridge: /marker not available (Gazebo not up yet?)"
                << std::endl;
    } else if (ok && failing) {
      std::cerr << "marker_bridge: /marker available" << std::endl;
    }
    failing = !ok;
  }
  return 0;
}
