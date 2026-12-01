#ifndef __ONENET_CONFIG_H__
#define __ONENET_CONFIG_H__

/* ==================== OneNET 平台参数（烧录前替换为你的真实参数） ==================== */
#define ONENET_PRODUCT_ID     "YOUR_ONENET_PRODUCT_ID"
#define ONENET_DEVICE_NAME    "YOUR_ONENET_DEVICE_NAME"

/* MQTT 服务器 */
#define ONENET_MQTT_HOST      "mqtts.heclouds.com"
#define ONENET_MQTT_PORT      1883

/* 设备 Token（由 OneNET 平台生成，切勿将真实密钥提交到公开仓库） */
#define ONENET_TOKEN          "YOUR_ONENET_MQTT_TOKEN"

/* ==================== WiFi（烧录前填写） ==================== */
#define WIFI_SSID             "YOUR_WIFI_SSID"
#define WIFI_PASS             "YOUR_WIFI_PASSWORD"

/* ==================== 上报与保活 ==================== */
#define REPORT_INTERVAL_MS    20000U   /* 20 秒上报一次 */
#define MQTT_KEEPALIVE_S      60U      /* MQTT 保活（秒） */

/* ==================== 模拟模式 ====================
 * 0 = 真实：等 RA2E1 的 BMS 数据（现为真实模式）
 * 1 = 模拟：不接 RA2E1/BMS 也能上报假电池数据（调试用，已关闭） */
#define SIMULATE_BMS_DATA     0

/* ==================== 换电服务标识符 ==================== */
#define SWAP_SERVICE_IDENT    "swap"

#endif
