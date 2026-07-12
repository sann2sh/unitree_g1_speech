import os

# ---------------------------------------------------------------------------
# Configuration Constants
# ---------------------------------------------------------------------------
NETWORK_INTERFACE = os.environ.get("ROBOT_INTERFACE", "eth0")
HEARTBEAT_INTERVAL_S = 0.5          # 500 ms ping interval
HEARTBEAT_MISS_LIMIT = 3            # 3 missed → connection lost
TELEMETRY_BROADCAST_INTERVAL_S = 0.1  # 100 ms telemetry push to clients
SERVER_PORT = int(os.environ.get("SERVER_PORT", "8443"))
SSL_CERTFILE = os.environ.get("SSL_CERTFILE", "")
SSL_KEYFILE  = os.environ.get("SSL_KEYFILE",  "")
