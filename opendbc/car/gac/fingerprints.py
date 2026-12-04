from opendbc.car.gac.values import CAR

# no ECU answered openpilot's FW queries through the camera harness (2026-12-04)
FW_VERSIONS = {}

# FORK ONLY: CAN fingerprint so the car is recognized without FW versions (all bus 0 IDs seen in stock drives)
FINGERPRINTS = {
  CAR.GAC_AION_UT: [{
  131: 8, 352: 64, 363: 64, 379: 64, 380: 64, 388: 8, 392: 64, 403: 64,
  411: 64, 430: 8, 453: 64, 455: 32, 465: 64, 477: 64, 479: 64, 486: 64,
  487: 64, 520: 8, 523: 64, 527: 64, 563: 8, 596: 32, 597: 32, 611: 64,
  615: 64, 706: 64, 760: 8, 771: 32, 789: 32, 802: 8, 806: 8, 813: 64,
  814: 8, 824: 64, 835: 64, 836: 8, 845: 64, 858: 8, 885: 8, 903: 24,
  916: 32, 926: 8, 939: 8, 947: 64, 960: 32, 965: 8, 981: 8, 997: 8,
  999: 8, 1015: 8, 1296: 8, 1297: 8, 1300: 8, 1343: 8, 1344: 8, 1354: 8,
  1359: 8, 1507: 8, 1567: 8, 1982: 8, 1983: 8, 1984: 8, 1994: 8
  }],
}
