"""ArNetworking command numbers below the request catalog, as the robot and its clients use them."""

# Server to client.
SERVER_INTRODUCTION = 2
SERVER_CONNECTED = 5
SERVER_REJECTED = 6
# Sent empty after the catalog in the capture. Its meaning is unknown.
SERVER_CATALOG_END = 7
SERVER_LIST = 129
SERVER_LIST_ARGUMENTS_AND_RETURNS = 131
SERVER_LIST_GROUPS_AND_FLAGS = 133

# Client to server.
CLIENT_INTRODUCTION = 2
CLIENT_TCP_ONLY = 5
CLIENT_REQUEST = 129
CLIENT_REQUEST_STOP = 130

REJECT_REASON_BAD_LOGIN = 1
REJECT_REASON_WRONG_PROTOCOL = 4
