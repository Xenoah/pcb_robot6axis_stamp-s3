#pragma once
#include "cJSON.h"
#include "esp_err.h"
#include <cstddef>
#include <cstdint>
#include <string>
namespace mr6 {
constexpr size_t MAX_WIRE = 12288, MAX_PROGRAM = 6144;
// Ownership of returned state and project JSON is transferred to the caller.
bool jsonDepthOK(const char* p, size_t n);
void initRuntime();
bool claim(int fd);
void disconnect(int fd);
bool authenticated(int fd);
cJSON* execute(int fd, const cJSON* req, std::string& error);
cJSON* readState(int fd);
std::string bleSnapshot();
bool beginOTA(std::string& error);
bool otaStillSafe();
void endOTA(bool pendingReboot);
bool beginWiFi();
esp_err_t beginServer();
void beginBLE();
}
