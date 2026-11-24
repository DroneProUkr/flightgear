include(FlightGearComponent)

set(SOURCES
	InavXPlaneBackend.cxx
	VotInavBridge.cxx
	VotBfBridge.cxx
	VotJoystickRc.cxx
	VotShmVideoOut.cxx
	)

set(HEADERS
	FcSimBackend.hxx
	InavXPlaneBackend.hxx
	VotInavBridge.hxx
	VotBfBridge.hxx
	VotJoystickRc.hxx
	VotShmVideoOut.hxx
	)

flightgear_component(VotSim "${SOURCES}" "${HEADERS}")
