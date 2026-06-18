// ESP32 WiFi car with OLED + Ultrasonic + L298N control
// Hosts a local Access Point and acts as an HTTP Web Server.
// Displays mode banners, centered direction arrows, larger centered movement text, and distance.
// Uses ledc PWM for motor speed on ESP32.

#include <WiFi.h>
#include <WebServer.h>

// OLED
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ===== MOTOR DRIVER PINS =====
#define enA  5     // Enable/speed motors Right  (PWM)
#define in1 15
#define in2 16
#define in3 17
#define in4 19
#define enB  18    // Enable/speed motors Left   (PWM)

// PWM (ledc) channels and resolution
const int PWM_CH_A = 0;
const int PWM_CH_B = 1;
const int PWM_FREQ = 20000; // 20 kHz
const int PWM_RES = 8;      // 8-bit resolution (0-255)

// ===== Ultrasonic Pins =====
#define trigger 14
#define echoPin 27

// State
int mode = 0;
int Speed = 130;
int bt_data = 0;

// display behavior state
int prevMode = -1;
int prevBtData = -1;
unsigned long modeBannerMillis = 0;
bool showingModeBanner = false;

// direction display timing
bool directionShown = false;
unsigned long directionShownMillis = 0;
const unsigned long DIRECTION_DISPLAY_MS = 400; // show arrow for 400 ms

// Automatic mode parameters
const long AUTO_THRESHOLD = 30;   // cm threshold for obstacle
const unsigned long AUTO_TURN_MS = 350; // how long to turn left when obstacle detected

// WiFi WebServer
WebServer server(80);

// Embedded Web Dashboard HTML (Stored in Flash Memory)
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Techy Car - Control Center</title>
  <link rel="preconnect" href="https://fonts.googleapis.com">
  <link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
  <link href="https://fonts.googleapis.com/css2?family=Inter:wght@300;400;500;600;700&family=Orbitron:wght@500;700;900&display=swap" rel="stylesheet">
  <style>
    :root {
      --bg-color: #080b11;
      --panel-bg: rgba(17, 22, 37, 0.7);
      --panel-border: rgba(255, 255, 255, 0.08);
      --accent-color: #00f0ff;
      --accent-glow: rgba(0, 240, 255, 0.3);
      --success-color: #39ff14;
      --success-glow: rgba(57, 255, 20, 0.3);
      --warning-color: #ff9900;
      --warning-glow: rgba(255, 153, 0, 0.3);
      --danger-color: #ff0055;
      --danger-glow: rgba(255, 0, 85, 0.3);
      --text-main: #f0f4f8;
      --text-muted: #8a99ad;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
    body {
      background-color: var(--bg-color);
      background-image: 
        radial-gradient(at 0% 0%, rgba(13, 27, 42, 0.5) 0px, transparent 50%),
        radial-gradient(at 100% 100%, rgba(0, 240, 255, 0.05) 0px, transparent 50%),
        radial-gradient(at 50% 50%, rgba(8, 11, 17, 1) 0px, rgba(8, 11, 17, 0.95) 100%);
      background-attachment: fixed;
      color: var(--text-main);
      font-family: 'Inter', sans-serif;
      min-height: 100vh;
      overflow-x: hidden;
      padding: 20px;
    }
    .dashboard-container {
      max-width: 1200px;
      margin: 0 auto;
      display: grid;
      grid-template-columns: 1fr 1fr;
      grid-gap: 24px;
      padding-top: 15px;
    }
    @media (max-width: 900px) {
      .dashboard-container { grid-template-columns: 1fr; }
    }
    header {
      grid-column: 1 / -1;
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 20px;
      background: var(--panel-bg);
      border: 1px solid var(--panel-border);
      border-radius: 16px;
      backdrop-filter: blur(10px);
      box-shadow: 0 8px 32px 0 rgba(0, 0, 0, 0.37);
      margin-bottom: 8px;
    }
    .logo-container { display: flex; align-items: center; gap: 15px; }
    .logo-icon {
      width: 40px; height: 40px;
      background: linear-gradient(135deg, var(--accent-color), #7000ff);
      border-radius: 8px; display: flex; align-items: center; justify-content: center;
      box-shadow: 0 0 15px var(--accent-glow);
    }
    .logo-icon svg { width: 24px; height: 24px; fill: var(--text-main); }
    .logo-text h1 {
      font-family: 'Orbitron', sans-serif; font-size: 1.5rem; letter-spacing: 2px; font-weight: 900;
      background: linear-gradient(to right, #ffffff, var(--accent-color));
      -webkit-background-clip: text; -webkit-text-fill-color: transparent;
    }
    .logo-text p { font-size: 0.75rem; color: var(--text-muted); letter-spacing: 1px; text-transform: uppercase; margin-top: 2px; }
    .connection-badge {
      display: flex; align-items: center; gap: 10px; background: rgba(0, 0, 0, 0.3);
      padding: 8px 16px; border-radius: 20px; border: 1px solid rgba(255, 255, 255, 0.05);
    }
    .status-dot {
      width: 10px; height: 10px; background-color: var(--danger-color); border-radius: 50%;
      box-shadow: 0 0 10px var(--danger-glow); position: relative;
    }
    .status-dot.connected {
      background-color: var(--success-color); box-shadow: 0 0 10px var(--success-glow); animation: pulse 2s infinite;
    }
    @keyframes pulse {
      0% { transform: scale(1); box-shadow: 0 0 10px var(--success-glow); }
      50% { transform: scale(1.2); box-shadow: 0 0 20px var(--success-glow); }
      100% { transform: scale(1); box-shadow: 0 0 10px var(--success-glow); }
    }
    .status-text { font-size: 0.85rem; font-weight: 500; color: var(--text-muted); letter-spacing: 0.5px; }
    .status-text.connected { color: var(--text-main); }
    .card {
      background: var(--panel-bg); border: 1px solid var(--panel-border); border-radius: 16px;
      backdrop-filter: blur(12px); padding: 24px; box-shadow: 0 8px 32px 0 rgba(0, 0, 0, 0.3);
      transition: all 0.3s cubic-bezier(0.4, 0, 0.2, 1); position: relative; overflow: hidden;
    }
    .card::before {
      content: ''; position: absolute; top: 0; left: 0; width: 100%; height: 2px;
      background: linear-gradient(90deg, transparent, rgba(255, 255, 255, 0.05), transparent);
    }
    .card:hover { border-color: rgba(255, 255, 255, 0.12); box-shadow: 0 12px 40px 0 rgba(0, 0, 0, 0.4); }
    .card-title {
      font-family: 'Orbitron', sans-serif; font-size: 1.1rem; font-weight: 700; margin-bottom: 20px;
      letter-spacing: 1px; display: flex; align-items: center; gap: 10px; text-transform: uppercase;
      border-bottom: 1px solid rgba(255, 255, 255, 0.05); padding-bottom: 12px;
    }
    .card-title svg { width: 18px; height: 18px; fill: var(--accent-color); }
    .connection-grid { display: flex; flex-direction: column; gap: 15px; }
    .protocol-select-wrapper { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
    .protocol-option {
      background: rgba(255, 255, 255, 0.03); border: 1px solid var(--panel-border); border-radius: 10px;
      padding: 10px 6px; text-align: center; cursor: pointer; transition: all 0.2s ease;
      display: flex; flex-direction: column; align-items: center; gap: 6px;
    }
    .protocol-option:hover { background: rgba(255, 255, 255, 0.06); }
    .protocol-option.active {
      border-color: var(--accent-color); background: rgba(0, 240, 255, 0.08);
      box-shadow: 0 0 10px rgba(0, 240, 255, 0.1) inset;
    }
    .protocol-option svg { width: 20px; height: 20px; fill: var(--text-muted); }
    .protocol-option.active svg { fill: var(--accent-color); }
    .protocol-label { font-size: 0.8rem; font-weight: 600; letter-spacing: 0.5px; }
    .protocol-desc { font-size: 0.65rem; color: var(--text-muted); }
    .connect-btn {
      width: 100%; background: linear-gradient(135deg, var(--accent-color), #0099ff); color: #000;
      border: none; border-radius: 10px; padding: 14px; font-weight: 700; font-family: 'Orbitron', sans-serif;
      font-size: 0.95rem; cursor: pointer; transition: all 0.2s ease; display: flex; align-items: center;
      justify-content: center; gap: 10px; box-shadow: 0 4px 15px rgba(0, 240, 255, 0.25); letter-spacing: 1px;
    }
    .connect-btn:hover { transform: translateY(-2px); box-shadow: 0 6px 20px rgba(0, 240, 255, 0.4); filter: brightness(1.1); }
    .connect-btn:active { transform: translateY(0); }
    .connect-btn.connected {
      background: linear-gradient(135deg, var(--danger-color), #b3003b); color: var(--text-main);
      box-shadow: 0 4px 15px rgba(255, 0, 85, 0.25);
    }
    .connect-btn.connected:hover { box-shadow: 0 6px 20px rgba(255, 0, 85, 0.4); }
    .tip-box {
      background: rgba(255, 255, 255, 0.02); border-left: 3px solid var(--accent-color); border-radius: 4px;
      padding: 10px 14px; font-size: 0.8rem; line-height: 1.4; color: var(--text-muted);
    }
    .dpad-container { display: flex; flex-direction: column; align-items: center; justify-content: center; position: relative; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); grid-template-rows: repeat(3, 1fr); gap: 12px; width: 250px; height: 250px; margin-top: 10px; }
    .dpad-btn {
      background: rgba(255, 255, 255, 0.03); border: 1px solid var(--panel-border); border-radius: 12px;
      display: flex; align-items: center; justify-content: center; cursor: pointer; transition: all 0.15s ease;
    }
    .dpad-btn svg { width: 32px; height: 32px; fill: var(--text-muted); transition: all 0.15s ease; }
    .dpad-btn:hover { background: rgba(255, 255, 255, 0.07); }
    .dpad-btn:active, .dpad-btn.active {
      background: rgba(0, 240, 255, 0.15); border-color: var(--accent-color);
      box-shadow: 0 0 20px rgba(0, 240, 255, 0.3); transform: scale(0.95);
    }
    .dpad-btn:active svg, .dpad-btn.active svg { fill: var(--accent-color); filter: drop-shadow(0 0 5px var(--accent-glow)); }
    #btn-up { grid-column: 2 / 3; grid-row: 1 / 2; }
    #btn-left { grid-column: 1 / 2; grid-row: 2 / 3; }
    #btn-stop { grid-column: 2 / 3; grid-row: 2 / 3; background: rgba(255, 0, 85, 0.05); border-color: rgba(255, 0, 85, 0.2); }
    #btn-stop svg { fill: var(--danger-color); }
    #btn-stop:active, #btn-stop.active { background: rgba(255, 0, 85, 0.2); border-color: var(--danger-color); box-shadow: 0 0 20px rgba(255, 0, 85, 0.3); }
    #btn-right { grid-column: 3 / 4; grid-row: 2 / 3; }
    #btn-down { grid-column: 2 / 3; grid-row: 3 / 4; }
    .keyboard-hint { margin-top: 20px; font-size: 0.75rem; color: var(--text-muted); display: flex; gap: 15px; align-items: center; justify-content: center; }
    .key-cap { background: rgba(255, 255, 255, 0.1); border: 1px solid var(--panel-border); border-radius: 4px; padding: 3px 8px; font-family: monospace; font-weight: bold; color: var(--text-main); }
    .speed-slider-container { display: flex; flex-direction: column; gap: 20px; }
    .speed-value-display { display: flex; justify-content: space-between; align-items: flex-end; }
    .speed-number { font-family: 'Orbitron', sans-serif; font-size: 2.2rem; font-weight: 700; color: var(--accent-color); text-shadow: 0 0 10px var(--accent-glow); line-height: 1; }
    .speed-label { font-size: 0.85rem; color: var(--text-muted); text-transform: uppercase; letter-spacing: 1px; }
    .slider-wrapper { position: relative; padding: 10px 0; }
    .slider { -webkit-appearance: none; width: 100%; height: 6px; border-radius: 3px; background: rgba(255, 255, 255, 0.1); outline: none; cursor: pointer; }
    .slider::-webkit-slider-thumb {
      -webkit-appearance: none; height: 20px; width: 20px; border-radius: 50%; background: var(--accent-color);
      box-shadow: 0 0 10px var(--accent-color); cursor: pointer; margin-top: -7px; transition: transform 0.1s ease;
    }
    .slider::-webkit-slider-thumb:hover { transform: scale(1.2); }
    .speed-presets { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
    .preset-btn { background: rgba(255, 255, 255, 0.03); border: 1px solid var(--panel-border); border-radius: 8px; padding: 10px; font-family: 'Orbitron', sans-serif; font-size: 0.8rem; color: var(--text-main); cursor: pointer; transition: all 0.2s ease; }
    .preset-btn:hover { background: rgba(255, 255, 255, 0.08); border-color: rgba(255, 255, 255, 0.2); }
    .preset-btn.active { border-color: var(--accent-color); background: rgba(0, 240, 255, 0.08); }
    .modes-grid { display: flex; flex-direction: column; gap: 12px; }
    .mode-card { background: rgba(255, 255, 255, 0.02); border: 1px solid var(--panel-border); border-radius: 10px; padding: 14px 20px; display: flex; align-items: center; justify-content: space-between; cursor: pointer; transition: all 0.2s ease; }
    .mode-card:hover { background: rgba(255, 255, 255, 0.05); border-color: rgba(255, 255, 255, 0.15); }
    .mode-card.active { border-color: var(--accent-color); background: rgba(0, 240, 255, 0.08); box-shadow: 0 0 15px rgba(0, 240, 255, 0.08) inset; }
    .mode-info { display: flex; flex-direction: column; gap: 4px; }
    .mode-name { font-family: 'Orbitron', sans-serif; font-size: 0.95rem; font-weight: 700; letter-spacing: 0.5px; }
    .mode-desc { font-size: 0.75rem; color: var(--text-muted); }
    .mode-indicator { width: 14px; height: 14px; border: 2px solid var(--text-muted); border-radius: 50%; display: flex; align-items: center; justify-content: center; transition: all 0.2s ease; }
    .mode-card.active .mode-indicator { border-color: var(--accent-color); }
    .mode-card.active .mode-indicator::after { content: ''; width: 6px; height: 6px; background-color: var(--accent-color); border-radius: 50%; box-shadow: 0 0 5px var(--accent-color); }
    .telemetry-grid { display: grid; grid-template-columns: 1fr 1.2fr; gap: 20px; }
    @media (max-width: 500px) {
      .telemetry-grid { grid-template-columns: 1fr; }
    }
    .distance-gauge { display: flex; flex-direction: column; align-items: center; justify-content: center; background: rgba(0, 0, 0, 0.2); border-radius: 12px; padding: 20px; border: 1px solid rgba(255, 255, 255, 0.02); position: relative; }
    .gauge-svg { width: 130px; height: 130px; transform: rotate(-90deg); }
    .gauge-bg { fill: none; stroke: rgba(255, 255, 255, 0.05); stroke-width: 8; }
    .gauge-progress { fill: none; stroke: var(--success-color); stroke-width: 8; stroke-dasharray: 377; stroke-dashoffset: 377; stroke-linecap: round; transition: stroke-dashoffset 0.3s ease, stroke 0.3s ease; }
    .distance-value-wrapper { position: absolute; display: flex; flex-direction: column; align-items: center; justify-content: center; top: 50%; left: 50%; transform: translate(-50%, -50%); }
    .distance-num { font-family: 'Orbitron', sans-serif; font-size: 1.8rem; font-weight: 700; line-height: 1; }
    .distance-unit { font-size: 0.75rem; color: var(--text-muted); margin-top: 2px; text-transform: uppercase; letter-spacing: 0.5px; }
    .oled-emulator-card { background: #000; border: 4px solid #333; border-radius: 8px; padding: 10px; font-family: monospace; color: #fff; height: 140px; display: flex; flex-direction: column; box-shadow: 0 0 15px rgba(0, 0, 0, 0.8) inset; position: relative; }
    .oled-emulator-card::after { content: ''; position: absolute; top: 0; right: 0; bottom: 0; left: 0; background: linear-gradient(rgba(18, 16, 16, 0) 50%, rgba(0, 0, 0, 0.25) 50%), linear-gradient(90deg, rgba(255, 0, 0, 0.06), rgba(0, 255, 0, 0.02), rgba(0, 0, 255, 0.06)); background-size: 100% 4px, 6px 100%; z-index: 2; pointer-events: none; }
    .oled-header { font-size: 8px; color: #a0d8ff; border-bottom: 1px double #555; padding-bottom: 3px; margin-bottom: 5px; display: flex; justify-content: space-between; }
    .oled-screen { flex: 1; display: flex; flex-direction: column; align-items: center; justify-content: center; text-align: center; }
    .oled-display-title { font-size: 14px; font-weight: bold; color: #fff; text-shadow: 0 0 3px #fff; text-transform: uppercase; letter-spacing: 1px; }
    .oled-display-meta { font-size: 10px; color: #999; margin-top: 4px; }
    .oled-arrow-icon { font-size: 24px; line-height: 1; margin-bottom: 6px; text-shadow: 0 0 5px #fff; }
    .console-logger { grid-column: 1 / -1; background: rgba(5, 7, 12, 0.95); border: 1px solid var(--panel-border); border-radius: 12px; padding: 15px; font-family: monospace; font-size: 0.8rem; }
    .console-header { display: flex; justify-content: space-between; align-items: center; color: var(--text-muted); border-bottom: 1px solid rgba(255, 255, 255, 0.05); padding-bottom: 8px; margin-bottom: 10px; }
    .console-title { font-family: 'Orbitron', sans-serif; font-size: 0.75rem; letter-spacing: 1px; text-transform: uppercase; }
    .clear-console-btn { background: transparent; border: 1px solid rgba(255, 255, 255, 0.1); color: var(--text-muted); padding: 3px 8px; border-radius: 4px; cursor: pointer; font-size: 0.7rem; }
    .clear-console-btn:hover { color: var(--text-main); border-color: rgba(255, 255, 255, 0.2); }
    .console-output { height: 100px; overflow-y: auto; display: flex; flex-direction: column; gap: 4px; color: #2bf0ff; }
    .console-line { line-height: 1.4; }
    .console-line.system { color: var(--text-muted); }
    .console-line.tx { color: var(--success-color); }
    .console-line.rx { color: var(--accent-color); }
    .console-line.error { color: var(--danger-color); }
    .card-title-icon { display: flex; align-items: center; }
  </style>
</head>
<body>
  <header>
    <div class="logo-container">
      <div class="logo-icon">
        <svg viewBox="0 0 24 24">
          <path d="M18.92 6.01C18.72 5.42 18.16 5 17.5 5h-11c-.66 0-1.21.42-1.42 1.01L3 11.5V19c0 .55.45 1 1 1h1c.55 0 1-.45 1-1v-1h12v1c0 .55.45 1 1 1h1c.55 0 1-.45 1-1v-7.5l-2.08-5.99zM6.5 16c-.83 0-1.5-.67-1.5-1.5S5.67 13 6.5 13s1.5.67 1.5 1.5S7.33 16 6.5 16zm11 0c-.83 0-1.5-.67-1.5-1.5s.67-1.5 1.5-1.5 1.5.67 1.5 1.5-.67 1.5-1.5 1.5zM5 10l1.5-4.5h11L19 10H5z"/>
        </svg>
      </div>
      <div class="logo-text">
        <h1>Techy Robot</h1>
        <p>Control Center v2.0</p>
      </div>
    </div>
    <div class="connection-badge">
      <div class="status-dot" id="status-indicator"></div>
      <div class="status-text" id="status-label">DISCONNECTED</div>
    </div>
  </header>
  <div class="dashboard-container">
    <div class="card">
      <div class="card-title">
        <span class="card-title-icon">
          <svg viewBox="0 0 24 24"><path d="M19 13H5v-2h14v2z"/></svg>
        </span>
        Device Link
      </div>
      <div class="connection-grid">
        <div class="protocol-select-wrapper">
          <div class="protocol-option active" id="option-serial" onclick="selectProtocol('serial')">
            <svg viewBox="0 0 24 24">
              <path d="M21 11.01L18 8v2H9c-1.1 0-2-.9-2-2V5H5v3c0 2.21 1.79 4 4 4h9v2l3-3.01zM3 12.99L6 16v-2h9c1.1 0 2 .9 2 2v3h2v-3c0-2.21-1.79-4-4-4H6v-2l-3 2.99z"/>
            </svg>
            <div class="protocol-label">Web Serial</div>
            <div class="protocol-desc">Classic BT / USB</div>
          </div>
          <div class="protocol-option" id="option-ble" onclick="selectProtocol('ble')">
            <svg viewBox="0 0 24 24">
              <path d="M17.71 7.71L12 2h-1v7.59L6.41 4.7 5 6.11 10.89 12 5 17.89 6.41 19.3 11 14.41V22h1l5.71-5.71-4.3-4.29 4.3-4.29zM13 5.83l1.88 1.88L13 9.59V5.83zm0 12.34v-3.76l1.88 1.88L13 18.17z"/>
            </svg>
            <div class="protocol-label">BLE BT</div>
            <div class="protocol-desc">Wireless Direct</div>
          </div>
          <div class="protocol-option" id="option-wifi" onclick="selectProtocol('wifi')">
            <svg viewBox="0 0 24 24">
              <path d="M12 21l-1.42-1.42A15.96 15.96 0 0 1 6 12c0-4.42 3.58-8 8-8s8 3.58 8 8a15.96 15.96 0 0 1-4.58 7.58L16 21h-4zM12 3c-4.97 0-9 4.03-9 9 0 2.12.74 4.07 1.97 5.61L4.35 19c-.21.21-.21.54 0 .75s.54.21.75 0l1.39-1.39A9.96 9.96 0 0 0 12 21a9.96 9.96 0 0 0 5.51-2.64l1.39 1.39c.21.21.54.21.75 0s.21-.54 0-.75l-1.62-1.39A8.98 8.98 0 0 0 21 12c0-4.97-4.03-9-9-9z"/>
            </svg>
            <div class="protocol-label">WiFi AP</div>
            <div class="protocol-desc">Local Network</div>
          </div>
        </div>
        <div id="wifi-config" style="display: none; margin-top: 5px; margin-bottom: 5px;">
          <label style="font-size: 0.75rem; color: var(--text-muted); text-transform: uppercase; letter-spacing: 0.5px; display: block; margin-bottom: 5px; font-weight: 600;">ESP32 Server IP Address</label>
          <input type="text" id="wifi-ip" value="192.168.4.1" style="width: 100%; background: rgba(0,0,0,0.3); border: 1px solid var(--panel-border); border-radius: 8px; padding: 10px; color: var(--text-main); font-family: 'Orbitron', sans-serif; font-size: 0.9rem; text-align: center; outline: none;">
        </div>
        <button class="connect-btn" id="connect-button" onclick="toggleConnection()">CONNECT</button>
        <div class="tip-box" id="tip-text">
          <strong>Web Serial Mode:</strong> Make sure you have paired the ESP32 (named "TECHY_ROBOT1" or "TECHY_ROBOT2") in your OS settings first. Clicking CONNECT will open a prompt to select its COM port.
        </div>
      </div>
    </div>
    <div class="card">
      <div class="card-title">
        <span class="card-title-icon">
          <svg viewBox="0 0 24 24"><path d="M12 2C6.48 2 2 6.48 2 12s4.48 10 10 10 10-4.48 10-10S17.52 2 12 2zm1 15h-2v-6h2v6zm0-8h-2V7h2v2z"/></svg>
        </span>
        Speed Controller
      </div>
      <div class="speed-slider-container">
        <div class="speed-value-display">
          <div>
            <div class="speed-label">Current Velocity</div>
            <div class="speed-number" id="speed-num">130</div>
          </div>
          <div class="speed-label" style="text-align: right;">PWM Value (21-255)</div>
        </div>
        <div class="slider-wrapper">
          <input type="range" min="21" max="255" value="130" class="slider" id="speed-range" oninput="updateSpeed(this.value)">
        </div>
        <div class="speed-presets">
          <button class="preset-btn" onclick="setSpeedPreset(80)" id="preset-80">CRAWL (80)</button>
          <button class="preset-btn active" onclick="setSpeedPreset(150)" id="preset-150">CRUISE (150)</button>
          <button class="preset-btn" onclick="setSpeedPreset(255)" id="preset-255">TURBO (255)</button>
        </div>
      </div>
    </div>
    <div class="card">
      <div class="card-title">
        <span class="card-title-icon">
          <svg viewBox="0 0 24 24"><path d="M12 2C6.48 2 2 6.48 2 12s4.48 10 10 10 10-4.48 10-10S17.52 2 12 2zm1 17h-2v-2h2v2zm2.07-7.75l-1.41 1.41C12.39 13.9 12 14.5 12 16h-2v-.5c0-1.1.45-2.1 1.17-2.83l1.24-1.26c.37-.36.59-.86.59-1.41 0-1.1-.9-2-2-2s-2 .9-2 2H7c0-2.76 2.24-5 5-5s5 2.24 5 5c0 1.04-.42 1.99-1.07 2.75z"/></svg>
        </span>
        Steering Manual
      </div>
      <div class="dpad-container">
        <div class="dpad">
          <div class="dpad-btn" id="btn-up" onmousedown="handleButtonPress('UP')" onmouseup="handleButtonRelease()" ontouchstart="handleButtonPress('UP')" ontouchend="handleButtonRelease()">
            <svg viewBox="0 0 24 24"><path d="M4 12l1.41 1.41L11 7.83V20h2V7.83l5.58 5.59L20 12l-8-8-8 8z"/></svg>
          </div>
          <div class="dpad-btn" id="btn-left" onmousedown="handleButtonPress('LEFT')" onmouseup="handleButtonRelease()" ontouchstart="handleButtonPress('LEFT')" ontouchend="handleButtonRelease()">
            <svg viewBox="0 0 24 24"><path d="M20 11H7.83l5.59-5.59L12 4l-8 8 8 8 1.41-1.41L7.83 13H20v-2z"/></svg>
          </div>
          <div class="dpad-btn" id="btn-stop" onclick="triggerStop()">
            <svg viewBox="0 0 24 24"><path d="M6 6h12v12H6z"/></svg>
          </div>
          <div class="dpad-btn" id="btn-right" onmousedown="handleButtonPress('RIGHT')" onmouseup="handleButtonRelease()" ontouchstart="handleButtonPress('RIGHT')" ontouchend="handleButtonRelease()">
            <svg viewBox="0 0 24 24"><path d="M12 4l-1.41 1.41L16.17 11H4v2h12.17l-5.58 5.59L12 20l8-8-8-8z"/></svg>
          </div>
          <div class="dpad-btn" id="btn-down" onmousedown="handleButtonPress('DOWN')" onmouseup="handleButtonRelease()" ontouchstart="handleButtonPress('DOWN')" ontouchend="handleButtonRelease()">
            <svg viewBox="0 0 24 24"><path d="M20 12l-1.41-1.41L13 16.17V4h-2v12.17L5.41 10.76 4 12l8 8 8-8z"/></svg>
          </div>
        </div>
        <div class="keyboard-hint">
          <span>Control Keys:</span>
          <div>
            <span class="key-cap">W</span><span class="key-cap">A</span><span class="key-cap">S</span><span class="key-cap">D</span>
          </div>
          <span>or</span>
          <div>
            <span class="key-cap">▲</span><span class="key-cap">◀</span><span class="key-cap">▼</span><span class="key-cap">▶</span>
          </div>
        </div>
      </div>
    </div>
    <div class="card">
      <div class="card-title">
        <span class="card-title-icon">
          <svg viewBox="0 0 24 24"><path d="M12.87 15.07l-2.54-2.51.03-.03c1.74-1.94 2.98-4.17 3.71-6.53H17V4h-7V2H8v2H1v2h11.17C11.5 7.92 10.44 9.75 9 11.35 8.07 10.32 7.3 9.19 6.69 8h-2c.73 1.63 1.73 3.17 2.98 4.56l-5.09 5.02L4 19l5-5 3.11 3.11.76-2.04zM18.5 10h-2L12 22h2l1.12-3h4.75L21 22h2l-4.5-12zm-2.62 7l1.62-4.33L19.12 17h-3.24z"/></svg>
        </span>
        Operating Mode
      </div>
      <div class="modes-grid">
        <div class="mode-card active" id="mode-0" onclick="changeMode(0)">
          <div class="mode-info">
            <div class="mode-name">Manual Control (Mode 0)</div>
            <div class="mode-desc">Drive the car manually via D-pad or keyboard</div>
          </div>
          <div class="mode-indicator"></div>
        </div>
        <div class="mode-card" id="mode-1" onclick="changeMode(1)">
          <div class="mode-info">
            <div class="mode-name">Reserved (Mode 1)</div>
            <div class="mode-desc">Standard debug configuration, fixed speed 150</div>
          </div>
          <div class="mode-indicator"></div>
        </div>
        <div class="mode-card" id="mode-2" onclick="changeMode(2)">
          <div class="mode-info">
            <div class="mode-name">Auto Obstacle (Mode 2)</div>
            <div class="mode-desc">Autonomous obstacle avoidance, uses ultrasonic sensor</div>
          </div>
          <div class="mode-indicator"></div>
        </div>
      </div>
    </div>
    <div class="card" style="grid-column: 1 / -1;">
      <div class="card-title">
        <span class="card-title-icon">
          <svg viewBox="0 0 24 24"><path d="M12 2C6.48 2 2 6.48 2 12s4.48 10 10 10 10-4.48 10-10S17.52 2 12 2zm-1 17.93c-3.95-.49-7-3.85-7-7.93 0-.62.08-1.21.21-1.79L9 15v1c0 1.1.9 2 2 2v1.93zm6.9-2.54c-.26-.81-1-1.39-1.9-1.39h-1v-3c0-.55-.45-1-1-1H8v-2h2c.55 0 1-.45 1-1V7h2c1.1 0 2-.9 2-2v-.41c2.93 1.19 5 4.06 5 7.41 0 2.08-.8 3.97-2.1 5.39z"/></svg>
        </span>
        OLED Display Emulator & Real-time Telemetry
      </div>
      <div class="telemetry-grid">
        <div class="distance-gauge">
          <svg class="gauge-svg">
            <circle class="gauge-bg" cx="65" cy="65" r="55"></circle>
            <circle class="gauge-progress" id="gauge-bar" cx="65" cy="65" r="55"></circle>
          </svg>
          <div class="distance-value-wrapper">
            <div class="distance-num" id="distance-val">---</div>
            <div class="distance-unit">Distance</div>
          </div>
        </div>
        <div class="oled-emulator-card">
          <div class="oled-header">
            <span>SSD1306 128x64 Emulator</span>
            <span id="oled-mode-banner">MANUAL MODE</span>
          </div>
          <div class="oled-screen" id="oled-content">
            <div class="oled-display-title">TECHY ROBOT</div>
            <div class="oled-display-meta">Ready to connect...</div>
          </div>
        </div>
      </div>
    </div>
    <div class="console-logger">
      <div class="console-header">
        <div class="console-title">Console Diagnostics</div>
        <button class="clear-console-btn" onclick="clearConsole()">Clear Logs</button>
      </div>
      <div class="console-output" id="console-out">
        <div class="console-line system">[System] Welcome to Techy Robot Control Console. Select connection method to start.</div>
      </div>
    </div>
  </div>
  <script>
    let connectionType = 'serial';
    let isConnected = false;
    let currentMode = 0;
    let currentSpeed = 130;
    let serialPort = null;
    let serialWriter = null;
    let serialReader = null;
    let keepReading = false;
    const BLE_SERVICE_UUID = '4fafc201-1fb5-459e-8fcc-c5c9c331914b';
    const BLE_CHARACTERISTIC_UUID = 'beb5483e-36e1-4688-b7f5-ea07361b26a8';
    let bleDevice = null;
    let bleCharacteristic = null;
    let wifiIpAddress = '192.168.4.1';
    let wifiPollInterval = null;
    const pressedKeys = new Set();
    let currentDirectionState = null;
    const statusIndicator = document.getElementById('status-indicator');
    const statusLabel = document.getElementById('status-label');
    const connectButton = document.getElementById('connect-button');
    const tipText = document.getElementById('tip-text');
    const speedNum = document.getElementById('speed-num');
    const speedRange = document.getElementById('speed-range');
    const distanceVal = document.getElementById('distance-val');
    const gaugeBar = document.getElementById('gauge-bar');
    const consoleOut = document.getElementById('console-out');
    const oledContent = document.getElementById('oled-content');
    const oledModeBanner = document.getElementById('oled-mode-banner');
    const wifiConfig = document.getElementById('wifi-config');

    window.addEventListener('load', () => {
      const hostname = window.location.hostname;
      if (hostname && hostname !== 'localhost' && hostname !== '127.0.0.1' && hostname.startsWith('192.168.')) {
        document.getElementById('wifi-ip').value = hostname;
        selectProtocol('wifi');
        logConsole(`Hosted directly on ESP32! Pre-set IP to ${hostname}`, 'system');
      }
    });

    function selectProtocol(type) {
      if (isConnected) {
        logConsole('Cannot switch protocol while connected.', 'error');
        return;
      }
      connectionType = type;
      document.getElementById('option-serial').classList.toggle('active', type === 'serial');
      document.getElementById('option-ble').classList.toggle('active', type === 'ble');
      document.getElementById('option-wifi').classList.toggle('active', type === 'wifi');
      if (type === 'serial') {
        wifiConfig.style.display = 'none';
        tipText.innerHTML = `<strong>Web Serial Mode:</strong> Make sure you have paired the ESP32 (named "TECHY_ROBOT1" or "TECHY_ROBOT2") in your OS settings first. Clicking CONNECT will open a prompt to select its COM port.`;
      } else if (type === 'ble') {
        wifiConfig.style.display = 'none';
        tipText.innerHTML = `<strong>Web Bluetooth BLE Mode:</strong> Enables direct connection without virtual serial ports. Requires flashing the BLE firmware to the ESP32 first. Compatible with mobile Chrome on Android.`;
      } else if (type === 'wifi') {
        wifiConfig.style.display = 'block';
        tipText.innerHTML = `<strong>WiFi AP Mode:</strong> Connect your computer/phone to the car's SSID network (e.g. <strong>TECHY_CAR_WIFI</strong>), specify the IP address, and click CONNECT to control over HTTP.`;
      }
      logConsole(`Connection protocol set to: ${type.toUpperCase()}`, 'system');
    }

    function logConsole(message, type = 'system') {
      const line = document.createElement('div');
      line.className = `console-line ${type}`;
      const time = new Date().toLocaleTimeString();
      let prefix = '[System]';
      if (type === 'tx') prefix = '[TX ➔]';
      if (type === 'rx') prefix = '[RX ↵]';
      if (type === 'error') prefix = '[ERR ⚠]';
      line.textContent = `[${time}] ${prefix} ${message}`;
      consoleOut.appendChild(line);
      consoleOut.scrollTop = consoleOut.scrollHeight;
      if (consoleOut.childNodes.length > 150) {
        consoleOut.removeChild(consoleOut.firstChild);
      }
    }

    function clearConsole() {
      consoleOut.innerHTML = '';
      logConsole('Logs cleared.', 'system');
    }

    function updateConnectionState(connected, deviceName = '') {
      isConnected = connected;
      if (connected) {
        statusIndicator.classList.add('connected');
        statusLabel.classList.add('connected');
        statusLabel.textContent = `CONNECTED (${deviceName || connectionType.toUpperCase()})`;
        connectButton.textContent = 'DISCONNECT';
        connectButton.classList.add('connected');
        simulateOledWelcome();
      } else {
        statusIndicator.classList.remove('connected');
        statusLabel.classList.remove('connected');
        statusLabel.textContent = 'DISCONNECTED';
        connectButton.textContent = 'CONNECT';
        connectButton.classList.remove('connected');
        simulateOledDisconnect();
      }
    }

    async function toggleConnection() {
      if (isConnected) {
        await disconnectDevice();
      } else {
        await connectDevice();
      }
    }

    async function connectDevice() {
      logConsole(`Attempting ${connectionType.toUpperCase()} connection...`, 'system');
      if (connectionType === 'serial') {
        try {
          if (!('serial' in navigator)) {
            throw new Error("Web Serial API is not supported in this browser. Use Chrome, Edge, or Opera.");
          }
          serialPort = await navigator.serial.requestPort();
          await serialPort.open({ baudRate: 115200 });
          serialWriter = serialPort.writable.getWriter();
          keepReading = true;
          readSerialData();
          logConsole('Web Serial connected successfully!', 'system');
          updateConnectionState(true, 'SERIAL');
          setTimeout(() => {
            sendModeCommand(currentMode);
            sendSpeedCommand(currentSpeed);
          }, 1500);
        } catch (err) {
          logConsole(err.message, 'error');
          console.error(err);
          serialPort = null;
          serialWriter = null;
        }
      } else if (connectionType === 'ble') {
        try {
          if (!('bluetooth' in navigator)) {
            throw new Error("Web Bluetooth API is not supported in this browser or environment (HTTPS required).");
          }
          logConsole("Scanning for BLE devices advertising service " + BLE_SERVICE_UUID + "...", 'system');
          bleDevice = await navigator.bluetooth.requestDevice({
            filters: [{ name: 'TECHY_ROBOT1' }, { services: [BLE_SERVICE_UUID] }],
            optionalServices: [BLE_SERVICE_UUID]
          });
          logConsole(`Connecting to GATT Server on: ${bleDevice.name}...`, 'system');
          const server = await bleDevice.gatt.connect();
          logConsole("Fetching BLE Service...", 'system');
          const service = await server.getPrimaryService(BLE_SERVICE_UUID);
          logConsole("Fetching Characteristic...", 'system');
          bleCharacteristic = await service.getCharacteristic(BLE_CHARACTERISTIC_UUID);
          await bleCharacteristic.startNotifications();
          bleCharacteristic.addEventListener('characteristicvaluechanged', handleBleNotification);
          bleDevice.addEventListener('gattserverdisconnected', onBleDisconnected);
          logConsole('Web Bluetooth BLE connected successfully!', 'system');
          updateConnectionState(true, 'BLE');
          setTimeout(() => {
            sendModeCommand(currentMode);
            sendSpeedCommand(currentSpeed);
          }, 800);
        } catch (err) {
          logConsole(err.message, 'error');
          console.error(err);
          bleDevice = null;
          bleCharacteristic = null;
        }
      } else if (connectionType === 'wifi') {
        try {
          wifiIpAddress = document.getElementById('wifi-ip').value.trim();
          logConsole(`Connecting to WiFi ESP32 Web Server at http://${wifiIpAddress}...`, 'system');
          const controller = new AbortController();
          const id = setTimeout(() => controller.abort(), 2000);
          const response = await fetch(`http://${wifiIpAddress}/status`, { signal: id.signal });
          clearTimeout(id);
          if (response.ok) {
            const data = await response.json();
            logConsole('WiFi connected successfully!', 'system');
            updateConnectionState(true, 'WIFI');
            if (data && typeof data.distance !== 'undefined') {
              updateTelemetryDistance(data.distance);
            }
            setTimeout(() => {
              sendModeCommand(currentMode);
              sendSpeedCommand(currentSpeed);
            }, 500);
            wifiPollInterval = setInterval(async () => {
              try {
                const pollController = new AbortController();
                const pollId = setTimeout(() => pollController.abort(), 800);
                const res = await fetch(`http://${wifiIpAddress}/status`, { signal: pollController.signal });
                clearTimeout(pollId);
                if (res.ok) {
                  const pollData = await res.json();
                  if (pollData && typeof pollData.distance !== 'undefined') {
                    updateTelemetryDistance(pollData.distance);
                  }
                }
              } catch (e) {}
            }, 300);
          } else {
            throw new Error(`Server returned HTTP ${response.status}`);
          }
        } catch (err) {
          logConsole(`WiFi connection failed: ${err.message}. Make sure you are connected to the car's WiFi Access Point and the IP address is correct.`, 'error');
          console.error(err);
        }
      }
    }

    async function disconnectDevice() {
      logConsole('Disconnecting device...', 'system');
      if (connectionType === 'serial') {
        keepReading = false;
        if (serialReader) {
          try { await serialReader.cancel(); } catch(e){}
        }
        if (serialWriter) {
          try {
            await serialWriter.close();
            serialWriter.releaseLock();
          } catch(e){}
        }
        if (serialPort) {
          try { await serialPort.close(); } catch(e){}
        }
        serialPort = null;
        serialWriter = null;
        serialReader = null;
        logConsole('Serial disconnected.', 'system');
        updateConnectionState(false);
      } else if (connectionType === 'ble') {
        if (bleDevice && bleDevice.gatt.connected) {
          bleDevice.gatt.disconnect();
        }
      } else if (connectionType === 'wifi') {
        if (wifiPollInterval) {
          clearInterval(wifiPollInterval);
          wifiPollInterval = null;
        }
        logConsole('WiFi disconnected.', 'system');
        updateConnectionState(false);
      }
    }

    function onBleDisconnected() {
      logConsole('BLE device disconnected.', 'system');
      bleDevice = null;
      bleCharacteristic = null;
      updateConnectionState(false);
    }

    async function sendByte(value) {
      if (!isConnected) {
        console.warn("Attempted transmission while disconnected:", value);
        return;
      }
      if (connectionType === 'serial') {
        if (serialWriter) {
          try {
            const data = new Uint8Array([value]);
            await serialWriter.write(data);
            logConsole(`Sent byte: ${value}`, 'tx');
          } catch (err) {
            logConsole(`Serial write error: ${err.message}`, 'error');
          }
        }
      } else if (connectionType === 'ble') {
        if (bleCharacteristic) {
          try {
            const data = new Uint8Array([value]);
            await bleCharacteristic.writeValue(data);
            logConsole(`Sent BLE byte: ${value}`, 'tx');
          } catch (err) {
            logConsole(`BLE write error: ${err.message}`, 'error');
          }
        }
      } else if (connectionType === 'wifi') {
        try {
          const controller = new AbortController();
          const id = setTimeout(() => controller.abort(), 800);
          const response = await fetch(`http://${wifiIpAddress}/control?cmd=${value}`, { signal: id.signal });
          clearTimeout(id);
          if (response.ok) {
            const data = await response.json();
            logConsole(`WiFi command OK: ${value}`, 'tx');
            if (data && typeof data.distance !== 'undefined') {
              updateTelemetryDistance(data.distance);
            }
          } else {
            logConsole(`WiFi server returned status ${response.status}`, 'error');
          }
        } catch (err) {
          logConsole(`WiFi command error: ${err.message}`, 'error');
        }
      }
    }

    async function readSerialData() {
      while (serialPort && serialPort.readable && keepReading) {
        try {
          serialReader = serialPort.readable.getReader();
          const decoder = new TextDecoder();
          let buffer = '';
          while (keepReading) {
            const { value, done } = await serialReader.read();
            if (done) {
              break;
            }
            if (value) {
              buffer += decoder.decode(value);
              let lines = buffer.split('\n');
              buffer = lines.pop();
              for (let line of lines) {
                line = line.trim();
                if (line.length > 0) {
                  handleReceivedTelemetry(line);
                }
              }
            }
          }
        } catch (err) {
          if (keepReading) {
            logConsole(`Serial read error: ${err.message}`, 'error');
          }
        } finally {
          if (serialReader) {
            serialReader.releaseLock();
          }
        }
      }
    }

    function handleBleNotification(event) {
      const value = event.target.value;
      const decoder = new TextDecoder();
      const text = decoder.decode(value);
      handleReceivedTelemetry(text.trim());
    }

    function handleReceivedTelemetry(data) {
      logConsole(`Received: "${data}"`, 'rx');
      const distance = parseInt(data);
      if (!isNaN(distance)) {
        updateTelemetryDistance(distance);
      }
    }

    function updateTelemetryDistance(distance) {
      if (distance >= 999 || distance < 0) {
        distanceVal.textContent = '---';
        updateGauge(0);
        updateOledDistanceDisplay(999);
      } else {
        distanceVal.textContent = distance;
        const maxDist = 80;
        const progress = Math.min(100, Math.max(0, (distance / maxDist) * 100));
        updateGauge(progress, distance);
        updateOledDistanceDisplay(distance);
      }
    }

    function updateGauge(percent, distanceValue = 999) {
      const offset = 377 - (percent / 100) * 377;
      gaugeBar.style.dashoffset = offset; // fix key typo
      gaugeBar.style.strokeDashoffset = offset;
      if (distanceValue < 20) {
        gaugeBar.style.stroke = 'var(--danger-color)';
        document.querySelector('.distance-gauge').style.boxShadow = '0 0 15px var(--danger-glow) inset';
      } else if (distanceValue < 45) {
        gaugeBar.style.stroke = 'var(--warning-color)';
        document.querySelector('.distance-gauge').style.boxShadow = '0 0 15px var(--warning-glow) inset';
      } else {
        gaugeBar.style.stroke = 'var(--success-color)';
        document.querySelector('.distance-gauge').style.boxShadow = 'none';
      }
    }

    function changeMode(modeNum) {
      currentMode = modeNum;
      document.querySelectorAll('.mode-card').forEach((card, idx) => {
        card.classList.toggle('active', idx === modeNum);
      });
      let banner = "MANUAL MODE";
      let oledBannerText = "Manual    Mode";
      let byteValue = 8;
      if (modeNum === 1) {
        banner = "RESERVED";
        oledBannerText = "Mode Changed";
        byteValue = 9;
      } else if (modeNum === 2) {
        banner = "AUTO OBSTACLE";
        oledBannerText = "Automatic Mode";
        byteValue = 10;
      }
      oledModeBanner.textContent = banner;
      sendByte(byteValue);
      showOledBannerTemporarily(oledBannerText);
    }

    function updateSpeed(val) {
      currentSpeed = parseInt(val);
      speedNum.textContent = currentSpeed;
      speedRange.value = currentSpeed;
      document.getElementById('preset-80').classList.toggle('active', currentSpeed === 80);
      document.getElementById('preset-150').classList.toggle('active', currentSpeed === 150);
      document.getElementById('preset-255').classList.toggle('active', currentSpeed === 255);
      sendSpeedCommand(currentSpeed);
      if (currentDirectionState) {
        updateOledDriveState(currentDirectionState);
      }
    }

    function setSpeedPreset(val) {
      updateSpeed(val);
    }

    function handleButtonPress(direction) {
      if (currentMode !== 0) {
        logConsole("Control disabled: Not in manual mode.", 'system');
        return;
      }
      let byteVal = 5;
      if (direction === 'UP') byteVal = 1;
      if (direction === 'DOWN') byteVal = 2;
      if (direction === 'LEFT') byteVal = 3;
      if (direction === 'RIGHT') byteVal = 4;
      currentDirectionState = direction;
      sendByte(byteVal);
      clearDpadHighlights();
      let btnId = `btn-${direction.toLowerCase()}`;
      document.getElementById(btnId).classList.add('active');
      updateOledDriveState(direction);
    }

    function handleButtonRelease() {
      if (currentMode !== 0) return;
      currentDirectionState = 'STOP';
      sendByte(5);
      clearDpadHighlights();
      document.getElementById('btn-stop').classList.add('active');
      updateOledDriveState('STOP');
      setTimeout(() => {
        if (currentDirectionState === 'STOP') {
          document.getElementById('btn-stop').classList.remove('active');
        }
      }, 300);
    }

    function triggerStop() {
      currentDirectionState = 'STOP';
      sendByte(5);
      clearDpadHighlights();
      document.getElementById('btn-stop').classList.add('active');
      updateOledDriveState('STOP');
      setTimeout(() => {
        if (currentDirectionState === 'STOP') {
          document.getElementById('btn-stop').classList.remove('active');
        }
      }, 300);
    }

    function clearDpadHighlights() {
      document.getElementById('btn-up').classList.remove('active');
      document.getElementById('btn-left').classList.remove('active');
      document.getElementById('btn-right').classList.remove('active');
      document.getElementById('btn-down').classList.remove('active');
      document.getElementById('btn-stop').classList.remove('active');
    }

    function handleKeyChange() {
      let newDirection = null;
      if (pressedKeys.has('w') || pressedKeys.has('arrowup')) {
        newDirection = 'UP';
      } else if (pressedKeys.has('s') || pressedKeys.has('arrowdown')) {
        newDirection = 'DOWN';
      } else if (pressedKeys.has('a') || pressedKeys.has('arrowleft')) {
        newDirection = 'LEFT';
      } else if (pressedKeys.has('d') || pressedKeys.has('arrowright')) {
        newDirection = 'RIGHT';
      } else if (pressedKeys.has(' ') || pressedKeys.has('escape')) {
        newDirection = 'STOP';
      }
      if (newDirection !== currentDirectionState) {
        if (newDirection === null) {
          handleButtonRelease();
        } else if (newDirection === 'STOP') {
          triggerStop();
        } else {
          handleButtonPress(newDirection);
        }
      }
    }

    window.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT') return;
      const key = e.key.toLowerCase();
      if (['w', 's', 'a', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', ' ', 'escape'].includes(key)) {
        e.preventDefault();
        pressedKeys.add(key);
        handleKeyChange();
      }
    });

    window.addEventListener('keyup', (e) => {
      const key = e.key.toLowerCase();
      if (pressedKeys.has(key)) {
        pressedKeys.delete(key);
        handleKeyChange();
      }
    });

    function sendModeCommand(modeNum) {
      let byteVal = 8;
      if (modeNum === 1) byteVal = 9;
      if (modeNum === 2) byteVal = 10;
      sendByte(byteVal);
    }

    void function sendSpeedCommand(speedVal) {
      let clamped = Math.max(21, Math.min(255, speedVal));
      sendByte(clamped);
    }

    let isShowingOledBanner = false;
    let oledBannerTimeout = null;
    let oledLastDistance = 999;

    function simulateOledWelcome() {
      oledContent.innerHTML = `<div style="font-size: 16px; font-weight: bold; margin-top: 10px;">Welcome</div>`;
      setTimeout(() => {
        if (!isConnected) return;
        oledContent.innerHTML = `
          <div style="font-size: 16px; font-weight: bold; text-align: left; width: 100%;">${connectionType === 'wifi' ? 'WiFi AP' : 'Bluetooth'}</div>
          <div style="font-size: 16px; font-weight: bold; text-align: left; width: 100%; margin-top: 8px;">Car</div>
        `;
        setTimeout(() => {
          if (!isConnected) return;
          renderOledOperationalState();
        }, 1200);
      }, 1200);
    }

    function simulateOledDisconnect() {
      oledContent.innerHTML = `
        <div class="oled-display-title">TECHY ROBOT</div>
        <div class="oled-display-meta">Ready to connect...</div>
      `;
      oledModeBanner.textContent = 'DISCONNECTED';
      distanceVal.textContent = '---';
      updateGauge(0);
    }

    function renderOledOperationalState() {
      if (isShowingOledBanner) return;
      if (currentMode === 0 && currentDirectionState && currentDirectionState !== 'STOP') {
        let arrow = '▲';
        if (currentDirectionState === 'DOWN') arrow = '▼';
        if (currentDirectionState === 'LEFT') arrow = '◀';
        if (currentDirectionState === 'RIGHT') arrow = '▶';
        oledContent.innerHTML = `
          <div class="oled-arrow-icon">${arrow}</div>
          <div style="font-size: 12px; font-weight: bold; margin-top: 4px; letter-spacing: 1px;">${currentDirectionState}</div>
          <div style="position: absolute; top: 12px; right: 10px; text-align: right;">
            <div style="font-size: 8px; color: #a0d8ff;">Dist:</div>
            <div style="font-size: 11px; font-weight: bold;">${oledLastDistance === 999 ? '---' : oledLastDistance + 'cm'}</div>
          </div>
        `;
      } else {
        let distText = oledLastDistance >= 999 ? '---' : oledLastDistance;
        oledContent.innerHTML = `
          <div style="position: absolute; left: 10px; top: 15px; text-align: left;">
            <div style="font-size: 10px; color: #a0d8ff; margin-bottom: 2px;">Dist:</div>
            <div style="font-size: 20px; font-weight: bold;">${distText} <span style="font-size: 14px;">cm</span></div>
          </div>
          <div style="position: absolute; right: 10px; bottom: 15px; text-align: right;">
            <div style="font-size: 8px; color: #a0d8ff;">Speed:</div>
            <div style="font-size: 14px; font-weight: bold;">${currentSpeed}</div>
          </div>
        `;
      }
    }

    function showOledBannerTemporarily(msg) {
      isShowingOledBanner = true;
      if (oledBannerTimeout) clearTimeout(oledBannerTimeout);
      oledContent.innerHTML = `
        <div style="font-size: 14px; font-weight: bold; text-shadow: 0 0 4px #fff; width: 100%; border: 1px solid #fff; padding: 10px 0; margin-top: 5px;">
          ${msg}
        </div>
      `;
      oledBannerTimeout = setTimeout(() => {
        isShowingOledBanner = false;
        renderOledOperationalState();
      }, 1000);
    }

    function updateOledDriveState(direction) {
      renderOledOperationalState();
    }

    function updateOledDistanceDisplay(dist) {
      oledLastDistance = dist;
      renderOledOperationalState();
    }
  </script>
</body>
</html>
)rawliteral";

void setup() {
  Serial.begin(115200);

  // Pins
  pinMode(trigger, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  // Setup PWM channels and attach pins
  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES);
  ledcAttachPin(enA, PWM_CH_A);

  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(enB, PWM_CH_B);

  // OLED Init
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED Failed!");
    while (1);
  }

  // --- Welcome sequence ---
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(10, 10);
  display.print("Welcome");
  display.display();
  delay(1200);

  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(0, 10);
  display.print("WiFi Server");
  display.setCursor(0, 34);
  display.setTextSize(2);
  display.print("Car");
  display.display();
  delay(1200);

  // Set up local Access Point
  Serial.print("Setting up local Access Point 'TECHY_CAR_WIFI'...");
  WiFi.softAP("TECHY_CAR_WIFI", "12345678");
  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP Address: ");
  Serial.println(IP);

  // Set up Web Server routes
  server.on("/", handleRoot);
  server.on("/control", handleControl);
  server.on("/status", handleStatus);
  server.begin();
  Serial.println("HTTP server started.");

  // initial values
  prevMode = mode;
  prevBtData = -1;
}

void loop() {
  // Read ultrasonic once per loop
  long dist = Ultrasonic_read();

  // Handle WiFi Web Server client requests
  server.handleClient();

  // ===== MODES =====
  if (bt_data == 8) { mode = 0; Stop(); }        // Manual
  if (bt_data == 9) { mode = 1; Speed = 150; }   // Reserved
  if (bt_data == 10) { mode = 2; Speed = 255; }   // Auto obstacle

  // write PWM using ledc (0-255)
  ledcWrite(PWM_CH_A, Speed);
  ledcWrite(PWM_CH_B, Speed);

  // If mode changed, show 1s banner
  if (mode != prevMode) {
    showingModeBanner = true;
    modeBannerMillis = millis();
    if (mode == 0) {
      showModeBanner("Manual    Mode");
    } else if (mode == 2) {
      showModeBanner("Automatic Mode");
    } else {
      showModeBanner("Mode Changed");
    }
    prevMode = mode;
  }

  // If banner is showing and 1 second passed, clear and continue
  if (showingModeBanner && (millis() - modeBannerMillis > 1000)) {
    showingModeBanner = false;
    display.clearDisplay();
    display.display();
  }

  // Clear directionShown if time elapsed
  if (directionShown && (millis() - directionShownMillis > DIRECTION_DISPLAY_MS)) {
    directionShown = false;
    // If not showing a mode banner, refresh distance display
    if (!showingModeBanner) {
      showDistance(dist);
    }
  }

  // ===== MANUAL MODE =====
  if (mode == 0) {
    // movement commands
    if (bt_data == 1) {
      forword();
      showDirectionAndDistance(0, dist);   // 0 = forward arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 2) {
      backword();
      showDirectionAndDistance(2, dist);   // 2 = backward arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 3) {
      turnLeft();
      showDirectionAndDistance(3, dist);   // 3 = left arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 4) {
      turnRight();
      showDirectionAndDistance(1, dist);   // 1 = right arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 5) {
      Stop();
      showDirectionAndDistance(4, dist);   // 4 = stop
      directionShown = true;
      directionShownMillis = millis();
    }

    // Reset bt_data after processing so it doesn't trigger repeatedly.
    if (bt_data >= 1 && bt_data <= 5) {
      bt_data = -1;
    }

    prevBtData = bt_data;
  }

  // ===== AUTO OBSTACLE MODE =====
  if (mode == 2) {
    if (dist > AUTO_THRESHOLD) {
      forword_auto();
    } else {
      Stop();
      delay(40);
      turnLeft();
      ledcWrite(PWM_CH_A, Speed);
      ledcWrite(PWM_CH_B, Speed);
      delay(AUTO_TURN_MS);
      forword_auto();
    }

    if (!showingModeBanner) {
      showDistance(dist);
    }
  }

  // Only show distance in manual/reserved modes if we did NOT just draw the direction
  if (!showingModeBanner) {
    if (mode == 0) {
      if (!directionShown) {
        showDistance(dist);
      }
    } else if (mode != 2) {
      showDistance(dist);
    }
  }

  delay(40);
}

// ===== HTTP ENDPOINT HANDLERS =====

void handleRoot() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/html", index_html);
}

void handleControl() {
  if (server.hasArg("cmd")) {
    int val = server.arg("cmd").toInt();
    bt_data = val;
    Serial.print("WiFi Control cmd: ");
    Serial.println(bt_data);

    if (bt_data > 20) {
      Speed = bt_data;
      if (Speed < 0) Speed = 0;
      if (Speed > 255) Speed = 255;
    }
  }
  
  long dist = Ultrasonic_read();
  String json = "{\"distance\":" + String(dist) + 
                ",\"mode\":" + String(mode) + 
                ",\"speed\":" + String(Speed) + "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void handleStatus() {
  long dist = Ultrasonic_read();
  String json = "{\"distance\":" + String(dist) + 
                ",\"mode\":" + String(mode) + 
                ",\"speed\":" + String(Speed) + "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

// ===== OLED / DISPLAY HELPERS =====

void showModeBanner(const char* msg) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(0, 18);
  display.print(msg);
  display.display();
}

void showDistance(long d) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.print("Dist:");
  display.setCursor(0, 24);
  display.setTextSize(2);
  if (d >= 999) {
    display.print("---");
  } else {
    display.print(d);
  }
  display.setTextSize(2);
  display.print(" cm");
  display.display();
}

// ===== Centered arrow + larger centered movement text =====
void showDirectionAndDistance(int direction, long d) {
  display.clearDisplay();
  display.setTextColor(WHITE);

  int cx = SCREEN_WIDTH / 2;
  int cy = 24;

  if (direction == 0) {
    display.fillTriangle(cx, cy - 18, cx - 16, cy + 12, cx + 16, cy + 12, WHITE);
  } 
  else if (direction == 2) {
    display.fillTriangle(cx, cy + 18, cx - 16, cy - 12, cx + 16, cy - 12, WHITE);
  } 
  else if (direction == 1) {
    display.fillTriangle(cx + 18, cy, cx - 12, cy - 16, cx - 12, cy + 16, WHITE);
  } 
  else if (direction == 3) {
    display.fillTriangle(cx - 18, cy, cx + 12, cy - 16, cx + 12, cy + 16, WHITE);
  } 
  else {
    display.fillRect(cx - 14, cy - 14, 28, 28, WHITE);
  }

  String label;
  switch (direction) {
    case 0: label = "FORWARD"; break;
    case 1: label = "RIGHT"; break;
    case 2: label = "BACK"; break;
    case 3: label = "LEFT"; break;
    default: label = "STOP"; break;
  }

  int ts = 2;
  int charWidth = 6 * ts;
  int textWidth = label.length() * charWidth;
  int textX = (SCREEN_WIDTH - textWidth) / 2;
  if (textX < 0) textX = 0;
  display.setTextSize(ts);
  display.setCursor(textX, 48);
  display.print(label);

  display.setTextSize(1);
  display.setCursor(78, 0);
  display.print("Dist:");

  display.setCursor(78, 10);
  display.setTextSize(2);
  if (d >= 999) {
    display.print("---");
  } else {
    display.print(d);
  }
  display.setTextSize(1);
  display.print("cm");

  display.display();
}

// ===== ULTRASONIC FUNCTION =====
long Ultrasonic_read() {
  digitalWrite(trigger, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return 999;
  return duration / 29 / 2;
}
// ===== MOTOR CONTROL =====
void forword() {
  // Old turnLeft: goes forward
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void backword() {
  // Old turnRight: goes backward
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void turnLeft() {
  // Old backword: turns left
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnRight() {
  // Old forword: turns right
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void Stop() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}

void forword_auto() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}
