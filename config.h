#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <IPAddress.h>

// =====================================================
// ========== Device Configuration =====================
// =====================================================

// Device ID - used across all HTTP communications
#define DEVICE_ID "ETCOM-001"

// =====================================================
// ========== Network Configuration ====================
// =====================================================

// MAC Address (ENC28J60)
#define MAC_ADDRESS { 0x02, 0x11, 0xA5, 0x7C, 0xB2, 0x36 }

// Static IP Configuration (used when DHCP fails)
#define STATIC_IP_ADDR      192, 168, 0, 200
#define STATIC_GATEWAY_ADDR 192, 168, 0, 1
#define STATIC_MASK_ADDR    255, 255, 255, 0
#define STATIC_DNS_ADDR     8, 8, 8, 8

// =====================================================
// ========== Backend Server Configuration =============
// =====================================================

// Backend API Server
#define BACKEND_API_IP   43, 200, 77, 84
#define BACKEND_API_PORT 3000

// LAN Gateway (Optional - for network diagnostics)
// Note: Gateway test failure is non-critical if Backend is reachable
#define LAN_GATEWAY_IP   192, 168, 0, 1
#define LAN_GATEWAY_PORT 80

#endif // CONFIG_H
