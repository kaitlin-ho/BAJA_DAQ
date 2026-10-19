// #include <WiFi.h>
// #include "wifi_access_point.h"

// // Replace with your network credentials
// const char* ssid     = "ESP32AP";
// const char* password = "esp32password";

// // Set web server port number to 80
// WiFiServer server(80);

// // Variable to store the HTTP request
// String header;

// // Auxiliar variables to store the current output state
// String output26State = "off";
// String output27State = "off";

// // Assign output variables to GPIO pins
// const int output26 = 26;
// const int output27 = 9;

// void wifiAccessPointSetup() {
//   // Initialize the output variables as outputs
//   pinMode(output26, OUTPUT);
//   pinMode(output27, OUTPUT);

//   Serial.println("Pin configs");

//   // Set outputs to LOW
//   digitalWrite(output26, LOW);
//   digitalWrite(output27, LOW);

//   Serial.println("Pins LOW");

//   // Connect to Wi-Fi network with SSID and password
//   Serial.println("Setting AP (Access Point)…");
//   // Remove the password parameter, if you want the AP (Access Point) to be open
//   // uses the softAP method, other optional parameters include 
//   // .softAP(const char* ssid, const char* password, int channel, int ssid_hidden, int max_connection)
//   WiFi.softAP(ssid, password);

//   Serial.println("set up wifi with softAP");

//   IPAddress IP = WiFi.softAPIP(); // gets the IP address and prints it to the serial monitor
//   Serial.print("AP IP address: ");
//   Serial.println(IP);

//   Serial.println("IP Address printed");
  
//   server.begin();

//   Serial.print("Begin server");
// }

// void wifiAccessPointLoop(){
//   WiFiClient client = server.available();   // Listen for incoming clients

//   if (client) {                             // If a new client connects,
//     Serial.println("New Client.");          // print a message out in the serial port
//     String currentLine = "";                // make a String to hold incoming data from the client
//     while (client.connected()) {            // loop while the client's connected
//       if (client.available()) {             // if there's bytes to read from the client,
//         char c = client.read();             // read a byte, then
//         Serial.write(c);                    // print it out the serial monitor
//         header += c;
//         if (c == '\n') {                    // if the byte is a newline character
//           // if the current line is blank, you got two newline characters in a row.
//           // that's the end of the client HTTP request, so send a response:
//           if (currentLine.length() == 0) {
//             // HTTP headers always start with a response code (e.g. HTTP/1.1 200 OK)
//             // and a content-type so the client knows what's coming, then a blank line:
//             client.println("HTTP/1.1 200 OK");
//             client.println("Content-type:text/html");
//             client.println("Connection: close");
//             client.println();
            
//             // turns the GPIOs on and off
//             if (header.indexOf("GET /26/on") >= 0) {
//               Serial.println("GPIO 26 on");
//               output26State = "on";
//               digitalWrite(output26, HIGH);
//             } else if (header.indexOf("GET /26/off") >= 0) {
//               Serial.println("GPIO 26 off");
//               output26State = "off";
//               digitalWrite(output26, LOW);
//             } else if (header.indexOf("GET /27/on") >= 0) {
//               Serial.println("GPIO 27 on");
//               output27State = "on";
//               digitalWrite(output27, HIGH);
//             } else if (header.indexOf("GET /27/off") >= 0) {
//               Serial.println("GPIO 27 off");
//               output27State = "off";
//               digitalWrite(output27, LOW);
//             }
            
//             // Display the HTML web page
//             client.println("<!DOCTYPE html><html>");
//             client.println("<head><meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">");
//             client.println("<link rel=\"icon\" href=\"data:,\">");
//             // CSS to style the on/off buttons 
//             // Feel free to change the background-color and font-size attributes to fit your preferences
//             client.println("<style>html { font-family: Helvetica; display: inline-block; margin: 0px auto; text-align: center;}");
//             client.println(".button { background-color: #4CAF50; border: none; color: white; padding: 16px 40px;");
//             client.println("text-decoration: none; font-size: 30px; margin: 2px; cursor: pointer;}");
//             client.println(".button2 {background-color: #555555;}</style></head>");
            
//             // Web Page Heading
//             client.println("<body><h1>ESP32 Web Server</h1>");
            
//             // Display current state, and ON/OFF buttons for GPIO 26  
//             client.println("<p>GPIO 26 - State " + output26State + "</p>");
//             // If the output26State is off, it displays the ON button       
//             if (output26State=="off") {
//               client.println("<p><a href=\"/26/on\"><button class=\"button\">ON</button></a></p>");
//             } else {
//               client.println("<p><a href=\"/26/off\"><button class=\"button button2\">OFF</button></a></p>");
//             } 
               
//             // Display current state, and ON/OFF buttons for GPIO 27  
//             client.println("<p>GPIO 27 - State " + output27State + "</p>");
//             // If the output27State is off, it displays the ON button       
//             if (output27State=="off") {
//               client.println("<p><a href=\"/27/on\"><button class=\"button\">ON</button></a></p>");
//             } else {
//               client.println("<p><a href=\"/27/off\"><button class=\"button button2\">OFF</button></a></p>");
//             }
//             client.println("</body></html>");
            
//             // The HTTP response ends with another blank line
//             client.println();
//             // Break out of the while loop
//             break;
//           } else { // if you got a newline, then clear currentLine
//             currentLine = "";
//           }
//         } else if (c != '\r') {  // if you got anything else but a carriage return character,
//           currentLine += c;      // add it to the end of the currentLine
//         }
//       }
//     }


//     // Clear the header variable
//     header = "";
//     // Close the connection
//     client.stop();
//     Serial.println("Client disconnected.");
//     Serial.println("");
//   }
// }


#include <WiFi.h>
#include "wifi_access_point.h"
#include "LoRa_rx.h"   // for the `packet` struct (change if it lives elsewhere)

static const char* ssid     = "ESP32AP";
static const char* password = "esp32password";

static WiFiServer server(80);

// latest data from the Teensy
static packet   latest;
static bool     haveData = false;
static uint32_t lastRxMs = 0;

// no data for this long = NOT SAMPLING
static const uint32_t SAMPLING_TIMEOUT_MS = 2000;

static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>Teensy Data</title>
<style>
  body { font-family: Helvetica, Arial, sans-serif; background: #f2f2f2;
         display: flex; justify-content: center; padding-top: 30px; }
  .box { background: #fff; border: 2px solid #333; border-radius: 8px;
         padding: 16px 24px; min-width: 280px; }
  h2   { margin: 0 0 12px 0; text-align: center; }
  table { border-collapse: collapse; width: 100%; }
  th, td { border: 1px solid #333; padding: 8px 12px; text-align: left; }
  th { background: #e8e8e8; }
  td.val { text-align: right; font-family: monospace; }
  #status.on  { color: #1a8f2e; font-weight: bold; }
  #status.off { color: #c62828; font-weight: bold; }
</style>
</head>
<body>
<div class="box">
  <h2>Teensy Data</h2>
  <table>
    <tr><th>Field</th><th>Value</th></tr>
    <tr><td>Status</td><td class="val" id="status" >--</td></tr>
    <tr><td>Time (ms)</td><td class="val" id="t">--</td></tr>
    <tr><td>a_x</td><td class="val" id="ax">--</td></tr>
    <tr><td>a_y</td><td class="val" id="ay">--</td></tr>
    <tr><td>a_z</td><td class="val" id="az">--</td></tr>
    <tr><td>w_x</td><td class="val" id="wx">--</td></tr>
    <tr><td>w_y</td><td class="val" id="wy">--</td></tr>
    <tr><td>w_z</td><td class="val" id="wz">--</td></tr>
  </table>
</div>
<script>
async function update() {
  try {
    const r = await fetch('/data');
    const d = await r.json();
    const s = document.getElementById('status');
    s.textContent = d.sampling ? 'SAMPLING' : 'NOT SAMPLING';
    s.className = 'val ' + (d.sampling ? 'on' : 'off');
    for (const k of ['t','ax','ay','az','wx','wy','wz'])
      document.getElementById(k).textContent = d[k];
  } catch (e) {}
}
setInterval(update, 250);
update();
</script>
</body>
</html>
)HTML";

void wifiAccessPointSetup() {
  WiFi.softAP(ssid, password);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  server.begin();
}

// called from main whenever a data packet arrives
// (keep this signature identical to the one in wifi_access_point.h)
void wifiSetData(const packet& p) {
  latest   = p;
  haveData = true;
  lastRxMs = millis();
}

// the web page no longer controls start/stop
bool wifiWantsRun() {
  return false;
}

static void sendData(WiFiClient& client) {
  bool sampling = haveData && (millis() - lastRxMs) < SAMPLING_TIMEOUT_MS;

  char json[200];
  snprintf(json, sizeof(json),
           "{\"sampling\":%s,\"t\":%lu,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
           "\"wx\":%.3f,\"wy\":%.3f,\"wz\":%.3f}",
           sampling ? "true" : "false",
           (unsigned long)latest.t_ms,
           latest.ax, latest.ay, latest.az,
           latest.wx, latest.wy, latest.wz);

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();
  client.print(json);
}

static void sendPage(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html");
  client.println("Connection: close");
  client.println();
  client.print(PAGE);
}

void wifiAccessPointLoop() {
  WiFiClient client = server.available();
  if (!client) return;

  // read just the request line; short timeout so LoRa polling isn't starved
  String req = "";
  uint32_t start = millis();
  while (client.connected() && millis() - start < 50) {
    if (client.available()) {
      char c = client.read();
      if (c == '\n') break;
      req += c;
    }
  }

  if (req.startsWith("GET /data")) sendData(client);
  else                             sendPage(client);

  client.stop();
}
