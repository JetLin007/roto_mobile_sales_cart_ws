// Reader.h 最小兼容桩（Linux ARM64 SDK V1.5）
//
// 背景：厂家 Linux SDK 只提供了 UHFReader.h + libUHFReader.so，未随包提供
//       UHFReader.h 第 5 行 #include "Reader.h" 所引用的 Reader.h。其中仅定义
//       回调类型 pRFIDCallBack / RFIDTagStruct / INT32 / CALLBACK。
//
// 本工程只使用同步 Inventory_G2 询查 API（不调用 InitRFIDCallBack 回调注册），
// 因此这里给出能让 UHFReader.h 通过 C++ 编译的最小声明：函数声明允许使用
// 不完整类型按值形参，我们不定义/调用该回调即可，ABI 不受影响。
// 若后续要启用厂家主动上传回调，请向厂家索取完整 Reader.h 整体替换本文件。
#ifndef UHF_READER_SHIM_READER_H
#define UHF_READER_SHIM_READER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CALLBACK
#define CALLBACK
#endif

typedef int32_t INT32;

// 完整布局未知；仅用于函数指针类型声明，本工程不实例化、不访问其成员。
struct RFIDTagStruct;

typedef void(CALLBACK *pRFIDCallBack)(struct RFIDTagStruct lpRfid, INT32 nEvt);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // UHF_READER_SHIM_READER_H
