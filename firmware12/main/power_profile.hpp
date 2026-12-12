#pragma once
namespace mr6::power_profile {
inline constexpr bool qualified=false;
// No hardware current/voltage limits assigned until the 12-port power chain
// and Basic-only monitor are designed and independently reviewed.
inline constexpr const char* hold="12出力用の24 V電源・遮断・監視が未成立のためARM禁止";
}
