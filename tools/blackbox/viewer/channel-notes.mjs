// What each channel means, in plain words: the channel picker searches these along with the names
// and shows them on hover. Exact names; ai/LOGGING.md has the precise definitions.
const aperture = 'Aperture told to open (it has no position feedback)';
const settled = 'Aperture has had time to finish opening';
const currents = Object.fromEntries(['leftFront', 'rightFront', 'leftRear', 'rightRear']
  .map(wheel => [`Drive/motors/${wheel}/currentAmps`, 'Current this drive motor draws']));

export const CHANNEL_NOTES = {
  pose: 'Where the robot is on the field, and its heading',
  velocity: 'How fast the robot is moving and turning',
  battery: 'Battery voltage',
  driveMode: 'What is driving: sticks, a path, holding still, or robot-centric after a fault',
  'loop/hz': 'Loops per second',
  'loop/totalNanos': 'How long each loop took',
  'follow/translationalErrorIn': 'How far the robot is off its path',
  'follow/headingErrorRad': "How far the robot's heading is off its path",
  'gamepad1/axes': "Driver's sticks and triggers",
  'gamepad1/buttons': "Driver's buttons",
  'gamepad2/axes': "Operator's sticks and triggers",
  'gamepad2/buttons': "Operator's buttons",
  'hubs/control/currentAmps': 'Current of everything on the Control Hub',
  'hubs/control/volts': 'Voltage at the Control Hub',

  'Drive/motors/power': 'Power sent to each wheel',
  'Drive/motors/velocityTps': 'Speed of each wheel (0 without the motor encoders)',
  ...currents,
  'Drive/odometryFallback': 'Driving robot-centric because odometry failed',

  'Shooter/rpm': 'How fast the flywheel is really spinning',
  'Shooter/smoothedRpm': 'Flywheel speed, smoothed: this decides at speed',
  'Shooter/targetRpm': 'How fast we told the flywheel to spin',
  'Shooter/atSpeed': 'Flywheel is close enough to its target to shoot',
  'Shooter/hood': 'Hood position',
  'Shooter/power': 'Power sent to the flywheel',

  'Transfer/apertureOpen': aperture,
  'Transfer/blockerOpen': aperture,
  'Transfer/apertureSettled': settled,
  'Transfer/blockerSettled': settled,
  'Transfer/shot': 'The shot under way: normal, kingshot, or forced at its time limit',
  'Transfer/skipping': 'What a normal shot would still wait on when a kingshot or forced shot feeds anyway',
  'Transfer/waitingOn': 'What a shot is waiting on before it feeds (rebuilt by Black Box in logs before Dec 22)',
  'Transfer/motorPower': 'Power sent to the feeder',
  'Transfer/velocityTps': 'Speed of the feeder (0 without its encoder)',
  'Intake/power': 'Power sent to the intake',
  'Intake/velocityTps': 'Speed of the intake (0 without its encoder)',
  'Flower/collecting': 'Flower mechanism is down',
  'Hive/RED/raised': "Which CELL of red's HIVE is up, from the tags the camera saw (worked out by Black Box)",
  'Hive/BLUE/raised': "Which CELL of blue's HIVE is up, from the tags the camera saw (worked out by Black Box)",

  'Turret/measuredDeg': 'Where the turret really is, from its encoder',
  'Turret/targetDeg': 'Where we told the turret to go',
  'Turret/goalAngleDeg': 'Where the goal is, as a turret angle',
  'Turret/angleDeg': 'Where the code thinks the turret is: the encoder, or an estimate without it',
  'Turret/aimErrorDeg': 'How far the turret is off the goal; blank with no goal',
  'Turret/offAimDeg': 'How far the turret is off where it should point, goal or not',
  'Turret/goalTxDeg': 'How far the goal is off the middle of the camera',
  'Turret/onTarget': 'Turret has settled on the goal',
  'Turret/nearAim': 'Turret is close enough to its aim to shoot at all',
  'Turret/goalCentred': "Camera sees enough tags to know the goal's middle",
  'Turret/goalDistanceIn': 'How far away the goal is: from the camera, moved along by odometry since',
  'Turret/goalHeightIn': 'How high the goal is, from the camera',
  'Turret/goalRateDegPerS': 'How fast the goal is moving across the view',
  'Turret/leadDeg': 'How far ahead the turret aims because the goal is moving',
  'Turret/trimDeg': 'Extra angle added because the turret stops short',
  'Turret/stopErrorDeg': 'How far off the turret landed at its last stop',
  'Turret/servoPosition': 'Position sent to the turret servos',
  'Turret/aimMode': 'What aims the turret: camera, the goal it remembers, odometry, stick, or holding',
  'Turret/encoderFault': 'Turret is not following its command (possible jam)',
  'Turret/encoderVolts': 'Raw voltage of the turret encoder',

  'Limelight/connected': 'Camera is connected',
  'Limelight/frameAgeMs': 'How old the latest camera picture is',
  'Limelight/frameIntervalMs': 'Time between camera pictures',
  'Limelight/tags/id': 'AprilTags the camera sees',

  'TagFix/x': 'Where the AprilTags say the robot is, X',
  'TagFix/y': 'Where the AprilTags say the robot is, Y',
  'TagFix/residualIn': 'How far odometry is from where the AprilTags say',
  'TagFix/headingErrorDeg': 'How far heading plus turret angle is off, by the AprilTags',
  'TagFix/status': 'What the position fix did, or why it did nothing',

  'Localizer/faulted': 'Odometry has failed',
};
