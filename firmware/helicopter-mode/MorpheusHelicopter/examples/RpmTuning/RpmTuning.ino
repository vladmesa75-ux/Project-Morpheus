#include <MorpheusHelicopter.h>

// CH6 starts/stops a fixed RPM target. CH3 varies collective; cyclic and yaw are off.
void setup() { heli::begin(heli::Profile::RpmTuning); }
void loop() { heli::service(); }
