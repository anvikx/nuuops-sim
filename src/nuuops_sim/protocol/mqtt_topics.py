# The robot broker topics NuuOps reads (MqttConfig.java defaults). LaserLocalizationScore is a
# data store field: the robot sends it only after a request on the matching req topic.
POSE_TOPIC = "itk/dt/robot/pose"
STATUS_TOPIC = "itk/dt/robot/status"
LOCALIZATION_SCORE_TOPIC = "itk/dt/dataStore/value/LaserLocalizationScore"
LOCALIZATION_SCORE_REQUEST_TOPIC = "itk/cmd/dataStore/subscribe/req/LaserLocalizationScore"
