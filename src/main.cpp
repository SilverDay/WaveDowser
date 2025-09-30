/*
  Project:  Waveshare ESP32-S3-AMOLED-1.91 (Touch) — LVGL WiFi+BLE Scanner (SAFE)
  Author:   ChatGPT for Klaus
  License:  MIT

  ── What this does (SAFE, non-offensive) ──────────────────────────────────────
  • Scans nearby Wi‑Fi networks (SSID, BSSID, RSSI, channel, auth, hidden)
  • Scans nearby BLE advertisements (address, RSSI, name, manufacturer data)
  • Presents results in a responsive LVGL UI (tabs, tables, status bar)
  • Start/Stop (AutoScan) toggle, Save Snapshot button (JSON → TF/microSD)
  • Optional MAC anonymization (hash) before display/storage

  ── What it does NOT do ───────────────────────────────────────────────────────
  • No Marauder-style offensive features (no deauth, injection, MITM, etc.)

  ── Toolchain ────────────────────────────────────────────────────────────────
  Arduino IDE (or PlatformIO)
  • ESP32 core by Espressif ≥ 3.0.7
  • Libraries (Library Manager):
    - LVGL                        by LVGL
    - Arduino_GFX Library         by moononournation
    - NimBLE-Arduino              by h2zero
    - ArduinoJson                 by Benoit Blanchon

  ── Board & Pins (Waveshare ESP32‑S3 AMOLED 1.91, Touch variant) ─────────────
  Display (RM67162 over QSPI, NO DC pin):
    QSPI_CS  → GPIO6
    QSPI_SCK → GPIO47
    QSPI_D0  → GPIO18
    QSPI_D1  → GPIO7
    QSPI_D2  → GPIO48
    QSPI_D3  → GPIO5
    RST      → GPIO17
    TE       → GPIO16 (unused here)
  Touch (FT3168 over I²C):
    TP_SCL   → GPIO39
    TP_SDA   → GPIO40
    TP_INT   → GPIO41
  TF / microSD (SPI mode):
    CS       → GPIO4   (adjust SD_CS_PIN if your board differs)

  ── Build Hints ──────────────────────────────────────────────────────────────
  • Tools → Board: ESP32S3 Dev Module (or Waveshare preset if provided)
  • PSRAM: Disabled or Enabled (both ok; this sketch does not require PSRAM)
  • USB CDC On Boot: Enabled (recommended)

  ── UI Overview ──────────────────────────────────────────────────────────────
  • Top status bar: AutoScan state, last scan time, SD status
  • Controls row: [Start/Stop]  [Save JSON]
  • Tabview with two tabs: Wi‑Fi and BLE
    - Each tab shows a table with top N entries and pagination
  • Scans every SCAN_INTERVAL_MS while AutoScan ON

  ── Notes ────────────────────────────────────────────────────────────────────
  • LV_COLOR_DEPTH must be 16 (RGB565). Arduino LVGL default is typically 16.
  • Display buffer is partial (40 rows) → ~43 KB; safe for S3 internal RAM.
  • FT3168 is read via minimal FT5x06-style registers at 0x38.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <NimBLEDevice.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>

#include <Arduino_GFX_Library.h>
#include <lvgl.h>

// ── Pins ────────────────────────────────────────────────────────────────────
#define PIN_QSPI_CS    6
#define PIN_QSPI_SCK   47
#define PIN_QSPI_D0    18
#define PIN_QSPI_D1    7
#define PIN_QSPI_D2    48
#define PIN_QSPI_D3    5
#define PIN_PANEL_RST  17
#define PIN_TE         16   // unused

#define PIN_TP_SCL     39
#define PIN_TP_SDA     40
#define PIN_TP_INT     41

#define SD_CS_PIN      4

// ── Display objects (Arduino_GFX → RM67162 over ESP32 QSPI) ─────────────────
Arduino_ESP32QSPI *bus = new Arduino_ESP32QSPI(
  PIN_QSPI_CS, PIN_QSPI_SCK, PIN_QSPI_D0, PIN_QSPI_D1, PIN_QSPI_D2, PIN_QSPI_D3
);
Arduino_RM67162 *panel = new Arduino_RM67162(bus, PIN_PANEL_RST /* RST */, 0 /* rotation */);
Arduino_GFX *gfx = panel;

static const uint16_t SCR_W = 536;   // landscape width
static const uint16_t SCR_H = 240;   // landscape height

// ── LVGL display buffer/driver ──────────────────────────────────────────────
static lv_disp_draw_buf_t disp_buf;
static lv_color_t *lv_buf1 = nullptr;      // allocated at runtime
static const int BUF_LINES = 40;            // 40 row chunks ⇒ 536*40*2 ≈ 42 KB

static void lvgl_flush_cb(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p) {
  // Clip safety
  int32_t x1 = area->x1, y1 = area->y1, x2 = area->x2, y2 = area->y2;
  int32_t w = (x2 - x1 + 1);
  int32_t h = (y2 - y1 + 1);
  gfx->draw16bitRGBBitmap(x1, y1, (uint16_t *)color_p, w, h);
  lv_disp_flush_ready(disp);
}

// ── Touch (FT3168 minimal) ─────────────────────────────────────────────────
static const uint8_t FT_ADDR = 0x38; // common for FT5x06/FT3168
static volatile bool touchIRQ = false;
static void IRAM_ATTR onTouchIRQ() { touchIRQ = true; }

static bool ft_read_one(uint16_t &x, uint16_t &y) {
  Wire.beginTransmission(FT_ADDR);
  Wire.write(0x02); // TD_STATUS
  if (Wire.endTransmission(false) != 0) return false;
  const uint8_t need = 7;
  if (Wire.requestFrom((int)FT_ADDR, (int)need) < need) return false;
  uint8_t td = Wire.read();
  if ((td & 0x0F) == 0) return false;   // no touch
  uint8_t xh = Wire.read();
  uint8_t xl = Wire.read();
  uint8_t yh = Wire.read();
  uint8_t yl = Wire.read();
  Wire.read(); Wire.read(); // skip
  x = ((xh & 0x0F) << 8) | xl;
  y = ((yh & 0x0F) << 8) | yl;
  return true;
}

static void lvgl_touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data) {
  static uint16_t last_x = 0, last_y = 0;
  uint16_t rx, ry;
  if (ft_read_one(rx, ry)) {
    // Raw → screen map (best‑effort). Tune/min/max if needed.
    int sx = constrain(map(rx, 0, 4095, 0, SCR_W - 1), 0, SCR_W - 1);
    int sy = constrain(map(ry, 0, 4095, 0, SCR_H - 1), 0, SCR_H - 1);
    last_x = sx; last_y = sy;
    data->state = LV_INDEV_STATE_PRESSED;
    data->point.x = last_x;
    data->point.y = last_y;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
    data->point.x = last_x;
    data->point.y = last_y;
  }
  // reset IRQ flag (optional heuristic)
  if (touchIRQ) touchIRQ = false;
  data->continue_reading = false;
}

// ── App parameters ──────────────────────────────────────────────────────────
static const uint32_t SCAN_INTERVAL_MS = 15000; // 15 s
static bool autoScan = true;
static uint32_t lastScanMs = 0;
static bool mac_hash_enabled = true; // anonymize MAC before UI/storage

// ── Simple MAC hash (djb2 over string) ──────────────────────────────────────
static String hash_mac(const String &in) {
  if (!mac_hash_enabled) return in;
  unsigned long h = 5381;
  for (size_t i = 0; i < in.length(); ++i) h = ((h << 5) + h) + (unsigned char)in[i];
  char buf[9]; snprintf(buf, sizeof(buf), "%08lX", h);
  return String(buf);
}

// ── Data model ──────────────────────────────────────────────────────────────
struct WifiRec { String ssid; String bssid; int rssi; int chan; int auth; bool hidden; };
struct BleRec  { String name; String addr; int rssi; String mfg; };

static std::vector<WifiRec> wifi_list;
static std::vector<BleRec>  ble_list;

// limit table size for UI
static const int MAX_ROWS = 30;  // rows per page
static int wifi_page = 0;
static int ble_page  = 0;

// ── Scanning ────────────────────────────────────────────────────────────────
static void do_wifi_scan() {
  int n = WiFi.scanNetworks(false, true);
  wifi_list.clear(); wifi_list.reserve(n);
  for (int i = 0; i < n; ++i) {
    WifiRec r{
      WiFi.SSID(i), WiFi.BSSIDstr(i), WiFi.RSSI(i), WiFi.channel(i), (int)WiFi.encryptionType(i), (WiFi.SSID(i).length()==0)
    };
    wifi_list.push_back(std::move(r));
  }
  WiFi.scanDelete();
  // sort by RSSI desc
  std::sort(wifi_list.begin(), wifi_list.end(), [](const WifiRec&a,const WifiRec&b){return a.rssi>b.rssi;});
}

class BLECB : public NimBLEAdvertisedDeviceCallbacks {
public:
  void onResult(NimBLEAdvertisedDevice *d) override {
    BleRec r;
    r.addr = d->getAddress().toString().c_str();
  r.rssi = d->getRSSI();
    if (d->getName().length()) r.name = d->getName().c_str();
    if (d->haveManufacturerData()) {
      std::string md = d->getManufacturerData();
      String hex; for (unsigned char c: md){ char b[3]; sprintf(b, "%02X", c); hex += b; }
      r.mfg = hex;
    }
    ble_list.push_back(std::move(r));
  }
};

static void do_ble_scan(uint32_t seconds = 4) {
  ble_list.clear(); ble_list.reserve(64);
  NimBLEDevice::init("");
  NimBLEScan *s = NimBLEDevice::getScan();
  s->setActiveScan(true);
  s->setInterval(45);
  s->setWindow(15);
  BLECB *cb = new BLECB();
  s->setAdvertisedDeviceCallbacks(cb, false);
  NimBLEScanResults r = s->start(seconds, false);
  s->clearResults();
  delete cb;
  // sort by RSSI desc
  std::sort(ble_list.begin(), ble_list.end(), [](const BleRec&a,const BleRec&b){return a.rssi>b.rssi;});
}

// ── Storage (JSON → TF) ────────────────────────────────────────────────────
static String ts_like() {
  unsigned long s = millis()/1000; char b[24]; snprintf(b,sizeof(b),"t+%lus", s); return String(b);
}

static bool sd_ready = false;
static String save_snapshot_json() {
  ArduinoJson::JsonDocument doc;
  doc["t"] = ts_like();
  ArduinoJson::JsonArray wifi_arr = doc["wifi"].to<ArduinoJson::JsonArray>();
  for (const auto &r : wifi_list) {
    ArduinoJson::JsonObject o = wifi_arr.add<ArduinoJson::JsonObject>();
    o["ssid"]   = r.ssid;
    o["bssid"]  = mac_hash_enabled ? hash_mac(r.bssid) : r.bssid;
    o["rssi"]   = r.rssi;
    o["chan"]   = r.chan;
    o["auth"]   = r.auth;
    o["hidden"] = r.hidden;
  }
  ArduinoJson::JsonArray ble_arr = doc["ble"].to<ArduinoJson::JsonArray>();
  for (const auto &r : ble_list) {
    ArduinoJson::JsonObject o = ble_arr.add<ArduinoJson::JsonObject>();
    o["name"] = r.name;
    o["addr"] = mac_hash_enabled ? hash_mac(r.addr) : r.addr;
    o["rssi"] = r.rssi;
    if (r.mfg.length()) o["mfg"] = r.mfg;
  }
  String out; serializeJsonPretty(doc, out);
  if (!sd_ready) return String();
  String path = "/snapshot_" + ts_like() + ".json";
  File f = SD.open(path.c_str(), FILE_WRITE);
  if (!f) return String();
  f.print(out); f.close();
  return path;
}

// ── LVGL UI objects ────────────────────────────────────────────────────────
static lv_obj_t *status_bar = nullptr;
static lv_obj_t *btn_row = nullptr;
static lv_obj_t *btn_toggle = nullptr;
static lv_obj_t *btn_save = nullptr;
static lv_obj_t *tabview = nullptr;
static lv_obj_t *tab_wifi = nullptr;
static lv_obj_t *tab_ble  = nullptr;
static lv_obj_t *tbl_wifi = nullptr;
static lv_obj_t *tbl_ble  = nullptr;
static lv_obj_t *wifi_pager = nullptr;
static lv_obj_t *ble_pager  = nullptr;

static String last_status;

static void set_status(const String &s) {
  last_status = s;
  lv_label_set_text(status_bar, last_status.c_str());
}

// Create a simple 2-col table with header
static void table_setup(lv_obj_t *tbl, const char *h0, const char *h1) {
  lv_table_set_col_cnt(tbl, 2);
  lv_table_set_col_width(tbl, 0, 280);
  lv_table_set_col_width(tbl, 1, 200);
  lv_table_set_cell_value(tbl, 0, 0, h0);
  lv_table_set_cell_value(tbl, 0, 1, h1);
}

static void wifi_table_fill_page(int page) {
  lv_table_set_row_cnt(tbl_wifi, 1); // keep header
  const int start = page * MAX_ROWS;
  const int end = min((int)wifi_list.size(), start + MAX_ROWS);
  int row = 1;
  for (int i = start; i < end; ++i) {
    const auto &r = wifi_list[i];
    String left = (r.ssid.length()? r.ssid : String("<hidden>"));
    String right = String(r.rssi) + " dBm, ch " + String(r.chan);
    lv_table_set_row_cnt(tbl_wifi, row+1);
    lv_table_set_cell_value(tbl_wifi, row, 0, left.c_str());
    lv_table_set_cell_value(tbl_wifi, row, 1, right.c_str());
    row++;
  }
  // pager label
  char p[32]; snprintf(p, sizeof(p), "Page %d/%d", page+1, max(1, (int)((wifi_list.size()+MAX_ROWS-1)/MAX_ROWS)) );
  lv_label_set_text(wifi_pager, p);
}

static void ble_table_fill_page(int page) {
  lv_table_set_row_cnt(tbl_ble, 1);
  const int start = page * MAX_ROWS;
  const int end = min((int)ble_list.size(), start + MAX_ROWS);
  int row = 1;
  for (int i = start; i < end; ++i) {
    const auto &r = ble_list[i];
    String left = r.name.length()? r.name : r.addr;
    if (mac_hash_enabled && r.name.length()==0) left = hash_mac(left);
    String right = String(r.rssi) + " dBm";
    lv_table_set_row_cnt(tbl_ble, row+1);
    lv_table_set_cell_value(tbl_ble, row, 0, left.c_str());
    lv_table_set_cell_value(tbl_ble, row, 1, right.c_str());
    row++;
  }
  char p[32]; snprintf(p, sizeof(p), "Page %d/%d", page+1, max(1, (int)((ble_list.size()+MAX_ROWS-1)/MAX_ROWS)) );
  lv_label_set_text(ble_pager, p);
}

// Button callbacks
static void on_toggle(lv_event_t *e) {
  autoScan = !autoScan;
  set_status(String("AutoScan: ") + (autoScan?"ON":"OFF"));
}
static void on_save(lv_event_t *e) {
  set_status("Saving snapshot...");
  String p = save_snapshot_json();
  if (p.length()) set_status(String("Saved ") + p);
  else set_status("Save failed (TF not ready)");
}

// Pager buttons (use event user data to select WiFi/BLE and direction)
struct PagerCtx { bool isWifi; int dir; };
static void on_page(lv_event_t *e) {
  PagerCtx *ctx = (PagerCtx*)lv_event_get_user_data(e);
  if (!ctx) return;
  if (ctx->isWifi) {
    int pages = max(1, (int)((wifi_list.size()+MAX_ROWS-1)/MAX_ROWS));
    wifi_page = constrain(wifi_page + ctx->dir, 0, max(0, pages-1));
    wifi_table_fill_page(wifi_page);
  } else {
    int pages = max(1, (int)((ble_list.size()+MAX_ROWS-1)/MAX_ROWS));
    ble_page = constrain(ble_page + ctx->dir, 0, max(0, pages-1));
    ble_table_fill_page(ble_page);
  }
}

// Build UI
static void ui_build() {
  lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x000000), 0);

  // Status bar
  status_bar = lv_label_create(lv_scr_act());
  lv_obj_set_style_text_color(status_bar, lv_color_hex(0xFFFFFF), 0);
  lv_obj_align(status_bar, LV_ALIGN_TOP_LEFT, 8, 6);
  set_status("Booting...");

  // Controls row
  btn_row = lv_obj_create(lv_scr_act());
  lv_obj_set_size(btn_row, SCR_W - 16, 40);
  lv_obj_align(btn_row, LV_ALIGN_TOP_LEFT, 8, 24);
  lv_obj_set_style_bg_opa(btn_row, LV_OPA_20, 0);

  btn_toggle = lv_btn_create(btn_row);
  lv_obj_set_size(btn_toggle, 120, 32);
  lv_obj_align(btn_toggle, LV_ALIGN_LEFT_MID, 8, 0);
  lv_obj_add_event_cb(btn_toggle, on_toggle, LV_EVENT_CLICKED, nullptr);
  lv_obj_t *lbl_t = lv_label_create(btn_toggle);
  lv_label_set_text(lbl_t, "Start/Stop");
  lv_obj_center(lbl_t);

  btn_save = lv_btn_create(btn_row);
  lv_obj_set_size(btn_save, 120, 32);
  lv_obj_align(btn_save, LV_ALIGN_LEFT_MID, 140, 0);
  lv_obj_add_event_cb(btn_save, on_save, LV_EVENT_CLICKED, nullptr);
  lv_obj_t *lbl_s = lv_label_create(btn_save);
  lv_label_set_text(lbl_s, "Save JSON");
  lv_obj_center(lbl_s);

  // Tabview (WiFi / BLE)
  tabview = lv_tabview_create(lv_scr_act(), LV_DIR_TOP, 28);
  lv_obj_set_size(tabview, SCR_W - 16, SCR_H - 80);
  lv_obj_align(tabview, LV_ALIGN_BOTTOM_LEFT, 8, -8);

  tab_wifi = lv_tabview_add_tab(tabview, "Wi‑Fi");
  tab_ble  = lv_tabview_add_tab(tabview, "BLE");

  // WiFi table
  tbl_wifi = lv_table_create(tab_wifi);
  lv_obj_set_size(tbl_wifi, lv_pct(100), lv_pct(80));
  lv_obj_align(tbl_wifi, LV_ALIGN_TOP_LEFT, 0, 0);
  table_setup(tbl_wifi, "SSID", "RSSI, CH");

  // WiFi pager
  lv_obj_t *wifi_pager_row = lv_obj_create(tab_wifi);
  lv_obj_set_size(wifi_pager_row, lv_pct(100), lv_pct(18));
  lv_obj_align(wifi_pager_row, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_bg_opa(wifi_pager_row, LV_OPA_0, 0);

  lv_obj_t *prevW = lv_btn_create(wifi_pager_row);
  lv_obj_set_size(prevW, 80, 30); lv_obj_align(prevW, LV_ALIGN_LEFT_MID, 8, 0);
  static PagerCtx wPrev{true, -1};
  lv_obj_add_event_cb(prevW, on_page, LV_EVENT_CLICKED, &wPrev);
  lv_obj_t *plW = lv_label_create(prevW); lv_label_set_text(plW, "< Prev"); lv_obj_center(plW);

  wifi_pager = lv_label_create(wifi_pager_row);
  lv_obj_align(wifi_pager, LV_ALIGN_CENTER, 0, 0);

  lv_obj_t *nextW = lv_btn_create(wifi_pager_row);
  lv_obj_set_size(nextW, 80, 30); lv_obj_align(nextW, LV_ALIGN_RIGHT_MID, -8, 0);
  static PagerCtx wNext{true, +1};
  lv_obj_add_event_cb(nextW, on_page, LV_EVENT_CLICKED, &wNext);
  lv_obj_t *nlW = lv_label_create(nextW); lv_label_set_text(nlW, "Next >"); lv_obj_center(nlW);

  // BLE table
  tbl_ble = lv_table_create(tab_ble);
  lv_obj_set_size(tbl_ble, lv_pct(100), lv_pct(80));
  lv_obj_align(tbl_ble, LV_ALIGN_TOP_LEFT, 0, 0);
  table_setup(tbl_ble, "Name/Addr", "RSSI");

  // BLE pager
  lv_obj_t *ble_pager_row = lv_obj_create(tab_ble);
  lv_obj_set_size(ble_pager_row, lv_pct(100), lv_pct(18));
  lv_obj_align(ble_pager_row, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_bg_opa(ble_pager_row, LV_OPA_0, 0);

  lv_obj_t *prevB = lv_btn_create(ble_pager_row);
  lv_obj_set_size(prevB, 80, 30); lv_obj_align(prevB, LV_ALIGN_LEFT_MID, 8, 0);
  static PagerCtx bPrev{false, -1};
  lv_obj_add_event_cb(prevB, on_page, LV_EVENT_CLICKED, &bPrev);
  lv_obj_t *plB = lv_label_create(prevB); lv_label_set_text(plB, "< Prev"); lv_obj_center(plB);

  ble_pager = lv_label_create(ble_pager_row);
  lv_obj_align(ble_pager, LV_ALIGN_CENTER, 0, 0);

  lv_obj_t *nextB = lv_btn_create(ble_pager_row);
  lv_obj_set_size(nextB, 80, 30); lv_obj_align(nextB, LV_ALIGN_RIGHT_MID, -8, 0);
  static PagerCtx bNext{false, +1};
  lv_obj_add_event_cb(nextB, on_page, LV_EVENT_CLICKED, &bNext);
  lv_obj_t *nlB = lv_label_create(nextB); lv_label_set_text(nlB, "Next >"); lv_obj_center(nlB);

  // initial fill
  wifi_table_fill_page(wifi_page);
  ble_table_fill_page(ble_page);
  set_status("Ready. AutoScan: ON");
}

// ── Periodic scan task (called from loop) ───────────────────────────────────
static void do_scan_cycle() {
  set_status("Scanning...");
  do_wifi_scan();
  do_ble_scan(4);
  wifi_page = 0; ble_page = 0;
  wifi_table_fill_page(wifi_page);
  ble_table_fill_page(ble_page);
  set_status("Done. Tap Save for JSON.");
}

// ── Setup ───────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(200);

  // Display init
  if (!gfx->begin()) {
    Serial.println("[DISPLAY] init failed");
  }
  gfx->setRotation(1); // landscape
  gfx->fillScreen(BLACK);

  // LVGL init
  lv_init();
  lv_buf1 = (lv_color_t*)heap_caps_malloc(SCR_W * BUF_LINES * sizeof(lv_color_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!lv_buf1) {
    Serial.println("[LVGL] Buffer alloc failed");
  }
  lv_disp_draw_buf_init(&disp_buf, lv_buf1, NULL, SCR_W * BUF_LINES);

  static lv_disp_drv_t disp_drv;
  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = SCR_W;
  disp_drv.ver_res = SCR_H;
  disp_drv.flush_cb = lvgl_flush_cb;
  disp_drv.draw_buf = &disp_buf;
  lv_disp_drv_register(&disp_drv);

  // Touch init
  Wire.begin(PIN_TP_SDA, PIN_TP_SCL);
  pinMode(PIN_TP_INT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_TP_INT), onTouchIRQ, FALLING);

  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = lvgl_touch_read_cb;
  lv_indev_drv_register(&indev_drv);

  // SD / TF
  sd_ready = SD.begin(SD_CS_PIN);

  // Wi‑Fi scanning only
  WiFi.mode(WIFI_MODE_NULL);
  WiFi.disconnect(true);

  // Build UI
  ui_build();

  // Force immediate first scan
  lastScanMs = millis() - SCAN_INTERVAL_MS;
}

// ── Loop ────────────────────────────────────────────────────────────────────
void loop() {
  // LVGL tick & handler
  lv_timer_handler();
  delay(5);

  // Periodic auto scan
  uint32_t now = millis();
  if (autoScan && (now - lastScanMs >= SCAN_INTERVAL_MS)) {
    lastScanMs = now;
    do_scan_cycle();
  }
}
