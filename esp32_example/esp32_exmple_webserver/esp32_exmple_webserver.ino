#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// 改成你的 Wi-Fi 名称和密码。手机、电脑也要连接这个 Wi-Fi。
const char* WIFI_SSID = "alumls";
const char* WIFI_PASSWORD = "27u4yr5k7hk4";

WebServer server(80);

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>板球系统摇杆测试</title>
  <style>
    * { box-sizing: border-box; }
    body {
      margin: 0; min-height: 100vh; display: grid; place-items: center;
      background: #101827; color: #f2f6ff; font-family: system-ui, sans-serif;
    }
    main { width: min(100%, 430px); padding: 24px; text-align: center; }
    h1 { font-size: 24px; margin: 0 0 8px; }
    p { color: #aebbd0; margin: 0 0 24px; }
    #pad {
      position: relative; width: min(78vw, 320px); aspect-ratio: 1;
      margin: 0 auto; border-radius: 50%; border: 3px solid #5186db;
      background: radial-gradient(circle, #1c3558 0%, #17263e 70%);
      touch-action: none; user-select: none; cursor: pointer;
    }
    #pad::before, #pad::after {
      content: ""; position: absolute; background: #3b5475;
      pointer-events: none;
    }
    #pad::before { width: 1px; height: 100%; left: 50%; }
    #pad::after { height: 1px; width: 100%; top: 50%; left: 0; }
    #knob {
      position: absolute; width: 72px; height: 72px; border-radius: 50%;
      left: 50%; top: 50%; transform: translate(-50%, -50%);
      background: #69a8ff; border: 5px solid #b5d5ff;
      box-shadow: 0 5px 20px #0008; pointer-events: none;
    }
    #values { margin-top: 22px; font-size: 25px; font-variant-numeric: tabular-nums; }
    #hint { margin-top: 10px; font-size: 14px; color: #aebbd0; }
  </style>
</head>
<body>
  <main>
    <h1>板球系统摇杆测试</h1>
    <p>拖动摇杆，查看 ESP32-S3 串口输出</p>
    <div id="pad"><div id="knob"></div></div>
    <div id="values">X: 0　Y: 0</div>
    <div id="hint">中心 (0, 0)，半径 R = 100；向右、向上为正</div>
  </main>
  <script>
    const pad = document.getElementById('pad');
    const knob = document.getElementById('knob');
    const values = document.getElementById('values');
    let activePointer = null;
    let x = 0, y = 0;
    let lastSent = 0;
    let inFlight = false;
    let pending = false;

    // 同一时刻只发一个请求；网络慢时只保留最新坐标。
    async function sendLatest() {
      if (inFlight) { pending = true; return; }
      inFlight = true;
      let sx, sy;
      do {
        pending = false;
        sx = x; sy = y;
        try {
          await fetch(`/joy?x=${sx}&y=${sy}`, { cache: 'no-store' });
        } catch (err) {
          // 断网时页面仍可回中；恢复后下次拖动会继续发送。
        }
      } while (pending || (x !== sx || y !== sy));
      inFlight = false;
    }

    function showAndSend(force = false) {
      values.textContent = `X: ${x}　Y: ${y}`;
      const now = Date.now();
      if (force || now - lastSent >= 50) {
        lastSent = now;
        sendLatest();
      }
    }

    function moveTo(e) {
      const box = pad.getBoundingClientRect();
      const travel = box.width / 2 - knob.offsetWidth / 2;
      let dx = e.clientX - (box.left + box.width / 2);
      let dy = e.clientY - (box.top + box.height / 2);
      const distance = Math.hypot(dx, dy);
      if (distance > travel) {
        dx *= travel / distance;
        dy *= travel / distance;
      }
      knob.style.transform = `translate(-50%, -50%) translate(${dx}px, ${dy}px)`;
      x = Math.round(dx / travel * 100);
      y = Math.round(-dy / travel * 100); // 屏幕向下为正，摇杆向上为正
      const radius = Math.hypot(x, y);
      if (radius > 100) {
        x = Math.trunc(x * 100 / radius);
        y = Math.trunc(y * 100 / radius);
      }
      showAndSend();
    }

    function release() {
      if (activePointer === null) return;
      activePointer = null;
      x = 0; y = 0;
      knob.style.transform = 'translate(-50%, -50%)';
      showAndSend(true);
    }

    pad.addEventListener('pointerdown', e => {
      if (activePointer !== null) return;
      activePointer = e.pointerId;
      pad.setPointerCapture(e.pointerId);
      moveTo(e);
      showAndSend(true);
    });
    pad.addEventListener('pointermove', e => {
      if (e.pointerId === activePointer) moveTo(e);
    });
    pad.addEventListener('pointerup', e => {
      if (e.pointerId === activePointer) release();
    });
    pad.addEventListener('pointercancel', release);
    window.addEventListener('blur', release);
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) release();
    });
  </script>
</body>
</html>
)HTML";

void handleJoystick() {
  if (!server.hasArg("x") || !server.hasArg("y")) {
    server.send(400, "text/plain", "Missing x or y");
    return;
  }

  int x = constrain(server.arg("x").toInt(), -100, 100);
  int y = constrain(server.arg("y").toInt(), -100, 100);
  const float radius = sqrtf(float(x * x + y * y));
  if (radius > 100.0f) {
    x = int(x * 100.0f / radius);
    y = int(y * 100.0f / radius);
  }

  Serial.printf("X=%d, Y=%d\n", x, y);
  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });
  server.on("/joy", HTTP_GET, handleJoystick);
  server.begin();

  Serial.print("Open http://");
  Serial.print(WiFi.localIP());
  Serial.println('/');
}

void loop() {
  server.handleClient();
  delay(2);
}
