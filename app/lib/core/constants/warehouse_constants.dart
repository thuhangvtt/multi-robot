import 'package:flutter/material.dart';

import '../../widgets/app_color.dart';

class WarehouseConstants {
  WarehouseConstants._();

  static const String defaultServerHost = '192.168.100.94';
  static const int defaultServerPort = 8000;

  static const String defaultEspHost = '192.168.100.101';
  static const String defaultEspPrefix = '192.168.100';

  static const int discoveryUdpPort = 50555;
  static const String discoveryProbe = 'DISCOVER_MULTI_ROBOT_SERVER';
  static const String discoveryServiceName = 'multi-robot-server';

  static const Duration apiTimeout = Duration(seconds: 2);
  static const Duration statePollInterval = Duration(milliseconds: 180);
  static const Duration cameraPollInterval = Duration(milliseconds: 340);
  static const Duration manualHoldInterval = Duration(milliseconds: 140);

  static const int maxTrailPoints = 90;
  static const double trailMinStepMm = 6.0;

  static const double defaultSandboxWidthMm = 2000.0;
  static const double defaultSandboxHeightMm = 1500.0;

  static const List<(String label, String host)> serverPresets = [
    ('Hotspot Laptop', '192.168.137.1'),
    ('Localhost', '127.0.0.1'),
    ('Mặc định', defaultServerHost),
  ];

  static const List<(String label, int lastOctet)> espPresets = [
    ('R1 (.101)', 101),
    ('R2 (.102)', 102),
    ('R3 (.103)', 103),
  ];

  static const List<(int hwId, String label)> fleetRobotChoices = [
    (1, 'R1 (ID 0)'),
    (2, 'R2 (ID 3)'),
    (3, 'R3 (ID 5)'),
  ];

  static const List<Color> robotColors = [
    AppColor.robot1,
    AppColor.robot2,
    AppColor.robot3,
  ];
}
