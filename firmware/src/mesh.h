// ProxiMesh ESP-NOW mesh link (optional, compiled only into env:glyph_mesh). See ../MESH-LINK.md.
// With TINK_PROXIMESH_MESH undefined this header declares nothing and mesh.cpp is empty.
#pragma once
#ifdef TINK_PROXIMESH_MESH
#include <Arduino.h>
#include <ArduinoJson.h>

namespace mesh {

void begin();  // after net::begin(): the Wi-Fi driver must be initialised
void loop();   // main loop: drain received frames, publish status, update the motion hold

// {"t":"mesh","op":"status"|"on"|"off"|"zone_on"|"zone_off"|"hold"|"release"} -> reply document
void handle(JsonObjectConst c, JsonDocument& out);

}  // namespace mesh
#endif
