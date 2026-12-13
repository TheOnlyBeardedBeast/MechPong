#pragma once

class PongState;

PongState &standByState();
PongState &calibrationState();
PongState &centerState();
PongState &matchInitState();
PongState &matchServeState();
PongState &serveProgressState();
PongState &matchRunState();
PongState &hitProgressState();
PongState &bounceProgressState();
PongState &alignBallState();
PongState &alignBallEndState();
PongState &centerStandByState();
