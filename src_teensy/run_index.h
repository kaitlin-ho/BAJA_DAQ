#pragma once

#include <ArduinoJson.h>
#include <SD.h>
#include <utility>

// Hold optional metadata until the next run finishes.
static JsonDocument pendingRunMetadata;

inline void pollRunMetadata()
{
  static char line[512];
  static size_t length = 0;
  static bool tooLong = false;

  // Read a line without waiting for more serial input.
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r') {
      continue;
    }
    if (ch == '\n') {
      if (length || tooLong) {
        JsonDocument input;
        if (tooLong || deserializeJson(input, line, length) ||
            !input.is<JsonObject>()) {
          Serial.println("Invalid metadata. Send one JSON object per line.");
        } else {
          pendingRunMetadata = std::move(input);
          Serial.println("Metadata queued for the next run.");
        }
      }
      length = 0;
      tooLong = false;
    } else if (length < sizeof(line)) {
      line[length++] = ch;
    } else {
      tooLong = true;
    }
  }
}

// Rebuild the catalog from the CSV files on the card, keeping known metadata.
inline bool refreshRunIndex(const char* finishedFilename)
{
  JsonDocument metadata = std::move(pendingRunMetadata);
  pendingRunMetadata.clear();
  const char* indexPath = "/event_information.json";
  const char* tempPath = "/event_information.tmp";
  const char* backupPath = "/event_information.bak";

  if (!SD.exists(indexPath) && SD.exists(backupPath) &&
      !SD.rename(backupPath, indexPath)) {
    return false;
  }

  JsonDocument previous;
  if (SD.exists(indexPath)) {
    File index = SD.open(indexPath, FILE_READ);
    if (!index || deserializeJson(previous, index) ||
        !previous["Saved Data"].is<JsonArray>()) {
      return false;
    }
  }

  File root = SD.open("/", FILE_READ);
  if (!root || !root.isDirectory()) {
    return false;
  }

  JsonDocument updated;
  JsonArray runs = updated["Saved Data"].to<JsonArray>();
  for (File file = root.openNextFile(); file; file = root.openNextFile()) {
    const String name = file.name();
    const bool isDirectory = file.isDirectory();
    file.close();
    if (isDirectory || (!name.endsWith(".csv") && !name.endsWith(".CSV"))) {
      continue;
    }

    JsonObject run = runs.add<JsonObject>();
    run["Filename"] = name;
    run["Date_Time"]["Date"] = nullptr;
    run["Date_Time"]["Time"] = nullptr;
    run["Event"] = nullptr;
    run["AdditionalNotes"] = nullptr;

    // Carry over metadata for CSVs already listed in the index.
    for (JsonObjectConst oldRun : previous["Saved Data"].as<JsonArrayConst>()) {
      const char* oldName = oldRun["Filename"] | "";
      if (name.equalsIgnoreCase(oldName)) {
        run.set(oldRun);
        run["Filename"] = name;
        break;
      }
    }

    if (name.equalsIgnoreCase(finishedFilename)) {
      if (metadata["Date"].is<const char*>()) {
        run["Date_Time"]["Date"] = metadata["Date"].as<const char*>();
      }
      if (metadata["Time"].is<const char*>()) {
        run["Date_Time"]["Time"] = metadata["Time"].as<const char*>();
      }
      if (metadata["Event"].is<const char*>()) {
        run["Event"] = metadata["Event"].as<const char*>();
      }
      if (metadata["AdditionalNotes"].is<const char*>()) {
        run["AdditionalNotes"] = metadata["AdditionalNotes"].as<const char*>();
      }
    }
  }
  root.close();

  // Write a complete replacement before moving the current index aside.
  if (updated.overflowed() ||
      (SD.exists(tempPath) && !SD.remove(tempPath))) {
    return false;
  }
  File temp = SD.open(tempPath, FILE_WRITE);
  if (!temp) {
    return false;
  }
  const bool complete = serializeJsonPretty(updated, temp) == measureJsonPretty(updated);
  temp.flush();
  temp.close();
  if (!complete || (SD.exists(backupPath) && !SD.remove(backupPath))) {
    return false;
  }
  if (SD.exists(indexPath) && !SD.rename(indexPath, backupPath)) {
    return false;
  }
  if (!SD.rename(tempPath, indexPath)) {
    if (SD.exists(backupPath)) {
      SD.rename(backupPath, indexPath);
    }
    return false;
  }
  return true;
}
