// Local WiFi credentials - COPY this file to LocalSecrets.h and fill in your values
// LocalSecrets.h is gitignored and will never be committed
#pragma once

// Your home WiFi credentials (Station mode)
#define STA_SSID              "YourWiFiName"
#define STA_PASSWORD          "YourWiFiPassword"

// Access Point password (for when the telescope creates its own network)
#define AP_PASSWORD           "YourAPPassword"

// Enable station mode to connect to your home WiFi
#define STA_ENABLED           true
#define STA_DHCP_ENABLED      true
