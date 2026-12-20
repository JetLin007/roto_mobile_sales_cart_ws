#ifndef __UHFREADER_H
#define __UHFREADER_H

#define UHFREADER_API __attribute__((visibility("default")))
#include "Reader.h"

UHFREADER_API void InitRFIDCallBack(pRFIDCallBack pUIDback, bool isBackUID, int FrmHandle);
UHFREADER_API int CloseNetPort(int FrmHandle);
UHFREADER_API int OpenNetPort(int Port,
	char* IPaddr,
	unsigned char* ComAdr,
	int* Frmhandle);

UHFREADER_API int CloseComPort();

UHFREADER_API int CloseSpecComPort(int FrmHandle);

UHFREADER_API int GetReaderInformation(unsigned char* ComAdr,				//读写器地址		
	unsigned char* VersionInfo,			//软件版本
	unsigned char* ReaderType,				//读写器型号
	unsigned char* TrType,		//支持的协议
	unsigned char* dmaxfre,           //当前读写器使用的最高频率
	unsigned char* dminfre,           //当前读写器使用的最低频率
	unsigned char* powerdBm,             //读写器的输出功率
	unsigned char* ScanTime,
	unsigned char* Ant,
	unsigned char* BeepEn,
	unsigned char* OutputRep,
	unsigned char* CheckAnt,
	int FrmHandle);//最大询查时间

UHFREADER_API int OpenComPort(char * port,
	unsigned char* address,
	unsigned char baud,
	int* FrmHandle);

UHFREADER_API int AutoOpenComPort(char* port,
	unsigned char* address,
	unsigned char baud,
	int* FrmHandle);

UHFREADER_API int Inventory_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char AdrTID,
	unsigned char LenTID,
	unsigned char TIDFlag,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);


UHFREADER_API int Fast_EPC_Inventory_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char ScanTime,
	unsigned char* Ant,
	unsigned char* pEPCList,
	int* Totallen,
	int* CardNum,
	int FrmHandle);
UHFREADER_API int InventoryMix_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char ReadMem,
	unsigned char* ReadAdr,
	unsigned char ReadLen,
	unsigned char* Psd,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,///////////////
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int InventoryExtMix_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char ParamCount,
	unsigned char* param,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char* Psd,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,///////////////
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);



UHFREADER_API int Inventory_EPC_G2(unsigned char* address,
	unsigned char MatchType,
	unsigned char* MatchLen,
	unsigned char* MatchOffset,
	unsigned char* EPCData,///////////////
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int Inventory_QT_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char InAnt,///////////////
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int ReadData_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char WordPtr,
	unsigned char Num,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int WriteData_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char WNum,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int WriteEPC_G2(unsigned char* address,
	unsigned char* Password,
	unsigned char* WriteEPC,
	unsigned char ENum,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int KillTag_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Killpwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Lock_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char select,
	unsigned char setprotect,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int BlockErase_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char WordPtr,
	unsigned char Num,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SetPrivacyByEPC_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SetPrivacyWithoutEPC_G2(unsigned char* address,
	unsigned char* Password,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int ResetPrivacy_G2(unsigned char* address,
	unsigned char* Password,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int CheckPrivacy_G2(unsigned char* address,
	unsigned char* readpro,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int EASConfigure_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char EAS,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int EASAlarm_G2(unsigned char* address,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int BlockLock_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char WrdPointer,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SingleTagInventory_G2(unsigned char* address,
	unsigned char* EPC,
	int* EPCLength,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int BlockWrite_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char WNum,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int InventorySingle_6B(unsigned char* address,
	unsigned char* Ant,
	unsigned char* ID_6B,
	int FrmHandle);

UHFREADER_API int InventoryMultiple_6B(unsigned char* address,
	unsigned char Condition,
	unsigned char StartAddress,
	unsigned char mask,
	unsigned char* ConditionContent,
	unsigned char* Ant,
	unsigned char* ID_6B,
	int* Cardnum,
	int FrmHandle);

UHFREADER_API int ReadData_6B(unsigned char* address,
	unsigned char* ID_6B,
	unsigned char StartAddress,
	unsigned char Num,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int WriteData_6B(unsigned char* address,
	unsigned char* ID_6B,
	unsigned char StartAddress,
	unsigned char* Writedata,
	unsigned char Writedatalen,
	unsigned char* writtenbyte,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Lock_6B(unsigned char* address,
	unsigned char* ID_6B,
	unsigned char StartAddress,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int CheckLock_6B(unsigned char* address,
	unsigned char* ID_6B,
	unsigned char StartAddress,
	unsigned char* ReLockState,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SetRegion(unsigned char* address,
	unsigned char dmaxfre,
	unsigned char dminfre,
	int FrmHandle);

UHFREADER_API int SetAddress(unsigned char* address,
	unsigned char ComAdrData,
	int FrmHandle);

UHFREADER_API int SetInventoryScanTime(unsigned char* address,
	unsigned char ScanTime,
	int FrmHandle);

UHFREADER_API int InSelfTestMode(unsigned char* address,
	bool IsSelfTestMode,
	int FrmHandle);

UHFREADER_API int SetBaudRate(unsigned char* address,
	unsigned char baud,
	int FrmHandle);

UHFREADER_API int SetDAC(unsigned char* address,
	unsigned char DACdata,
	int FrmHandle);

UHFREADER_API int GetDAC(unsigned char* address,
	unsigned char* DACdata,
	int FrmHandle);

UHFREADER_API int CheckPowerParameter(unsigned char* address,
	unsigned char* code,
	int FrmHandle);

UHFREADER_API int SolidifyDACandPowerlist(unsigned char* address,
	unsigned char* dBm_list,
	unsigned char* code,
	int FrmHandle);

UHFREADER_API int GetStartInformation(unsigned char* address,
	unsigned char* FreE,
	unsigned char* addrE,
	unsigned char* scnE,
	unsigned char* xpwrE,
	unsigned char* wgE,
	unsigned char* xRreadModeE,
	unsigned char* xModeParaE,
	unsigned char* xbpsE,
	unsigned char* xEasAccuE,
	int FrmHandle);

UHFREADER_API int SetRfPower(unsigned char* address,
	unsigned char PowerDbm,
	int FrmHandle);

UHFREADER_API int RfOutput(unsigned char* address,
	unsigned char OnOff,
	int FrmHandle);

UHFREADER_API int DeleteRfOutput(unsigned char* address,
	unsigned char* Reinfo,
	int FrmHandle);

UHFREADER_API int BuzzerAndLEDControl(unsigned char* address,
	unsigned char AvtiveTime,
	unsigned char SilentTime,
	unsigned char Times,
	int FrmHandle);

UHFREADER_API int SetWorkMode(unsigned char* address,
	unsigned char Read_mode,
	int FrmHandle);

UHFREADER_API int GetSystemParameter(unsigned char* address,
	unsigned char* Read_mode,
	unsigned char* Accuracy,
	unsigned char* RepCondition,
	unsigned char* RepPauseTime,
	unsigned char* ReadPauseTim,
	unsigned char* TagProtocol,
	unsigned char* MaskMem,
	unsigned char* MaskAdr,
	unsigned char* MaskLen,
	unsigned char* MaskData,
	unsigned char* TriggerTime,
	unsigned char* AdrTID,
	unsigned char* LenTID,
	int FrmHandle);

UHFREADER_API int SetEASSensitivity(unsigned char* ComAdr,
	unsigned char Accuracy,
	int FrmHandle);

UHFREADER_API int SetTriggerTime(unsigned char* ComAdr,
	unsigned char TriggerTime,
	int FrmHandle);

UHFREADER_API int SetMask(unsigned char* ComAdr,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int FrmHandle);

UHFREADER_API int SetResponsePamametersofAuto_runningMode(unsigned char* ComAdr,
	unsigned char RepCondition,
	unsigned char RepPauseTime,
	int FrmHandle);

UHFREADER_API int SetInventoryInterval(unsigned char* ComAdr,
	unsigned char ReadPauseTim,
	int FrmHandle);

UHFREADER_API int SelectTagType(unsigned char* ComAdr,
	unsigned char TagProtocol,
	int FrmHandle);

UHFREADER_API int SetAntennaMultiplexing(unsigned char* ComAdr,
	unsigned char Ant,
	int FrmHandle);

UHFREADER_API int SetBeepNotification(unsigned char* ComAdr,
	unsigned char BeepEn,
	int FrmHandle);

UHFREADER_API int SetReal_timeClock(unsigned char* ComAdr,
	unsigned char* paramer,
	int FrmHandle);

UHFREADER_API int GetTime(unsigned char* ComAdr,
	unsigned char* paramer,
	int FrmHandle);

UHFREADER_API int GetTagBufferInfo(unsigned char* ComAdr,
	unsigned char* Data,
	int* dataLength,
	int FrmHandle);

UHFREADER_API int ClearTagBuffer(unsigned char* ComAdr,
	int FrmHandle);

UHFREADER_API int SetRelay(unsigned char* ComAdr,
	unsigned char RelayTime,
	int FrmHandle);

UHFREADER_API int SetRevDelay(unsigned char* ComAdr,
	unsigned char RevDelay,
	int FrmHandle);

UHFREADER_API int GetRevDelay(unsigned char* ComAdr,
	unsigned char* RevDelay,
	int FrmHandle);

UHFREADER_API int GetGPIOStatus(unsigned char* ComAdr,
	unsigned char* OutputPin,
	int FrmHandle);

UHFREADER_API int SetGPIO(unsigned char* ComAdr,
	unsigned char OutputPin,
	int FrmHandle);

UHFREADER_API int SetNotificationPulseOutput(unsigned char* ComAdr,
	unsigned char OutputRep,
	int FrmHandle);

UHFREADER_API int ReadActiveModeData(unsigned char* ScanModeData,
	int* ValidDatalength,
	int FrmHandle);

UHFREADER_API int SetTIDParameter(unsigned char* address,
	unsigned char AdrTID,
	unsigned char LenTID,
	int FrmHandle);

UHFREADER_API int ChangeATMode(unsigned char* address,
	unsigned char ATMode,
	int FrmHandle);

UHFREADER_API int TransparentCMD(unsigned char* ComAdr,
	unsigned char timeout,
	unsigned char nlen,
	unsigned char* cmddata,
	unsigned char* recvLen,
	unsigned char* recvdata,
	int FrmHandle);

UHFREADER_API int SetSeriaNo(unsigned char* address,
	unsigned char* SeriaNo,
	int FrmHandle);

UHFREADER_API int GetSeriaNo(unsigned char* address,
	unsigned char* SeriaNo,
	int FrmHandle);

UHFREADER_API int EnableTestFreq(unsigned char* address,
	unsigned char* TestFreq,
	unsigned char GainIndex,
	int FrmHandle);

UHFREADER_API int GetADValue(unsigned char* address,
	unsigned char nFlag,
	unsigned char* ADValue,
	int FrmHandle);

UHFREADER_API int SetAValue(unsigned char* address,
	unsigned char nFlag,
	unsigned char* A1,
	unsigned char* A0,
	int FrmHandle);

UHFREADER_API int AutoTable(unsigned char* address,
	int FrmHandle);

UHFREADER_API int AutoOffset(unsigned char* address,
	int FrmHandle);

UHFREADER_API int GetAdjustPara(unsigned char* address,
	unsigned char* data,
	int FrmHandle);

UHFREADER_API int SetCheckAnt(unsigned char* address,
	unsigned char CheckAnt,
	int FrmHandle);

UHFREADER_API int GetCheckPWR(unsigned char* address,
	unsigned char* FWDPWR,
	unsigned char* REVPWR,
	int FrmHandle);


UHFREADER_API int SetTagCustomFunction(unsigned char* address,
	unsigned char* InlayType,
	int FrmHandle);

UHFREADER_API int GetMonza4QTWorkParamter_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* QTcontrol,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SetMonza4QTWorkParamter_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char QTcontrol,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);


UHFREADER_API int SetCommType(unsigned char* address,
	unsigned char CommType,
	int FrmHandle);

UHFREADER_API int SetDCOffset(unsigned char* address,
	unsigned char* DCOffset,
	int FrmHandle);

UHFREADER_API int SetQS(unsigned char* address,
	unsigned char Qvalue,
	unsigned char Session,
	int FrmHandle);

UHFREADER_API int GetQS(unsigned char* address,
	unsigned char* Qvalue,
	unsigned char* Session,
	int FrmHandle);

UHFREADER_API int GetModuleVersion(unsigned char* address,
	unsigned char* Version,
	int FrmHandle);
UHFREADER_API int SetFlashRom(unsigned char* address,
	int FrmHandle);

UHFREADER_API int ExtReadData_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char* WordPtr,
	unsigned char Num,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int ExtWriteData_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char WNum,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char* WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int InventoryBuffer_G2(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char AdrTID,
	unsigned char LenTID,
	unsigned char TIDFlag,///////////
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,///////////////
	int* BufferCount,
	int* TagNum,
	int FrmHandle);

UHFREADER_API int SetSaveLen(unsigned char* ComAdr,
	unsigned char SaveLen,
	int FrmHandle);
UHFREADER_API int GetSaveLen(unsigned char* ComAdr,
	unsigned char* SaveLen,
	int FrmHandle);
UHFREADER_API int ReadBuffer_G2(unsigned char* ComAdr,
	int* Totallen,
	int* CardNum,
	unsigned char* pEPCList,
	int FrmHandle);
UHFREADER_API int ClearBuffer_G2(unsigned char* ComAdr,
	int FrmHandle);
UHFREADER_API int GetBufferCnt_G2(unsigned char* ComAdr,
	int* Count,
	int FrmHandle);
UHFREADER_API int SetReadMode(unsigned char* ComAdr,
	unsigned char ReadMode,
	int FrmHandle);
UHFREADER_API int SetReadParameter(unsigned char* ComAdr,
	unsigned char* Parameter,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char AdrTID,
	unsigned char LenTID,
	unsigned char TIDFlag,///////////
	int FrmHandle);
UHFREADER_API int GetReadParameter(unsigned char* ComAdr,
	unsigned char* Parameter,
	int FrmHandle);
UHFREADER_API int WriteRfPower(unsigned char* address,
	unsigned char PowerDbm,
	int FrmHandle);

UHFREADER_API int ReadRfPower(unsigned char* address,
	unsigned char* PowerDbm,
	int FrmHandle);

UHFREADER_API int RetryTimes(unsigned char* address,
	unsigned char* Times,
	int FrmHandle);



UHFREADER_API int GetTMP_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char WordPtr,
	unsigned char WaitTime,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int ConfigAntNum(unsigned char* address,
	unsigned char* AntNum,
	int FrmHandle);

UHFREADER_API int SetUserPwd(unsigned char* address,
	unsigned char* UserPwd,
	int FrmHandle);

UHFREADER_API int GetUserPwd(unsigned char* address,
	unsigned char* UserPwd,
	int FrmHandle);//
UHFREADER_API int SetUTCTime(unsigned char* address,
	unsigned char* UTCTime,
	int FrmHandle);
UHFREADER_API int GetEMTmpData(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char SendUID,
	unsigned char NewSample,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* UID,
	unsigned char* SenserData,
	unsigned char* UTC,
	int* Errorcode,
	int FrmHandle);
UHFREADER_API int GetSPI(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char SPICmdSize,
	unsigned char SPIResSize,
	unsigned char SPISclk,
	unsigned char SPIInitDelay,
	unsigned char SPIInterval,
	unsigned char* SPICmd,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* SPIResData,
	int* Errorcode,
	int FrmHandle);
UHFREADER_API int ResetAlarm(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);
UHFREADER_API int SetCarrierTime(unsigned char* address,
	unsigned char* CarrierTime,
	int FrmHandle);
UHFREADER_API int SecondIdentify(unsigned char* address,
	unsigned char* Token1,
	unsigned char* Token2,
	unsigned char* Handle,
	int FrmHandle);
UHFREADER_API int FirstIdentify(unsigned char* address,
	unsigned char* RT,
	int FrmHandle);
UHFREADER_API int QueryAndIdentify(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* EPCLen,
	unsigned char* NewEPC,
	unsigned char* RSSI,
	unsigned char* KI,
	unsigned char* TID,
	int FrmHandle);
UHFREADER_API int SetHeartBeatTime(unsigned char* address,
	unsigned char* HeartBeatTime,
	int FrmHandle);

UHFREADER_API int SetFTime(unsigned char* address,
	unsigned char FTime,
	int FrmHandle);

UHFREADER_API int GetFTime(unsigned char* address,
	unsigned char* FTime,
	int FrmHandle);

UHFREADER_API int SetDRM(unsigned char* address,
	unsigned char DRM,
	int FrmHandle);
UHFREADER_API int GetDRM(unsigned char* address,
	unsigned char* DRM,
	int FrmHandle);

UHFREADER_API int SetAntennaA12(unsigned char* ComAdr,
	unsigned char SetOnce,
	unsigned char AntCfg1,
	unsigned char AntCfg2,
	int FrmHandle);

UHFREADER_API int OptAntenna(unsigned char* ComAdr,
	unsigned char opt,
	unsigned char SetOnce,
	unsigned char* AntCfg, int FrmHandle);

UHFREADER_API int GetReaderTemperature(unsigned char* address,
	unsigned char* PlusMinus,
	unsigned char* Temperature,
	int FrmHandle);

UHFREADER_API int MeasureReturnLoss(unsigned char* address,
	unsigned char* TestFreq,
	unsigned char Ant,
	unsigned char* ReturnLoss,
	int FrmHandle);

UHFREADER_API int StopImmediately(unsigned char* address, int FrmHandle);

UHFREADER_API int Untraceable_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char UFlag,
	unsigned char EPCHide,
	unsigned char NewEPCLen,
	unsigned char TIDHide,
	unsigned char UserHide,
	unsigned char Range,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);
UHFREADER_API int SetRfPowerByAnt(unsigned char* address, unsigned char* PowerDbm, int FrmHandle);
UHFREADER_API int GetRfPowerByAnt(unsigned char* address, unsigned char* PowerDbm, int FrmHandle);
UHFREADER_API int Inventory_FastBID_NXP(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum, int FrmHandle);

UHFREADER_API int Inventory_FastTID_NXP(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum, int FrmHandle);
UHFREADER_API int SetPowerMode(unsigned char* address,
	unsigned char* PowerMode, int FrmHandle);
UHFREADER_API int SetFilterTime(unsigned char* address,
	unsigned char FilterTime, int FrmHandle);
UHFREADER_API int GetFilterTime(unsigned char* address,
	unsigned char* FilterTime, int FrmHandle);

UHFREADER_API int GetTagTemperature(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char WordPtr,
	unsigned char WaitTime,
	unsigned char ReadWordPtr,
	unsigned char ReadWordCnt,
	unsigned char ReadWordFlag,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int GetTagTemperatureByTime(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char WordPtr,
	unsigned char WaitTime,
	unsigned char* tTime,
	unsigned char ReadWordPtr,
	unsigned char ReadWordCnt,
	unsigned char ReadWordFlag,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Inventory_Temperature(unsigned char* address,
	unsigned char ENum,
	unsigned char* EPC,
	unsigned char SelTarget,
	unsigned char SelAction,
	unsigned char WaitTime,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char inAnt,
	unsigned char Scantime,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int Inventory_Temperature_ltu32(unsigned char* address,
	unsigned char ENum,
	unsigned char* EPC,
	unsigned char SelTarget,
	unsigned char SelAction,
	unsigned char WaitTime,
	unsigned char QValue,
	unsigned char Session,
	unsigned char Target,
	unsigned char inAnt,
	unsigned char Scantime,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int Inventory_Temperature_Ast010(unsigned char* address,
	unsigned char QValue,
	unsigned char Session,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char Target,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum, int FrmHandle);


UHFREADER_API int Inventory_GB(unsigned char* address,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int InventoryMix_GB(unsigned char* address,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char ReadMem,
	unsigned char* ReadAdr,
	unsigned char ReadLen,
	unsigned char* Psd,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,///////////////
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int ReadData_GB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char ReadMem,
	unsigned char* WordPtr,
	unsigned char WordNum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int WriteData_GB(unsigned char* address,
	unsigned char* TagID,
	unsigned char WNum,
	unsigned char TNum,
	unsigned char WMem,
	unsigned char* WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int BlockErase_GB(unsigned char* address,
	unsigned char* EPC,
	unsigned char TNum,
	unsigned char EMem,
	unsigned char* WordPtr,
	unsigned char* ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Lock_GB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char LockMem,
	unsigned char Cfg,
	unsigned char Action,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int KillTag_GB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char* Killpwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Inventory_JB(unsigned char* address,
	unsigned char Algo,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int InventoryMix_JB(unsigned char* address,
	unsigned char Algo,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char MaskFlag,
	unsigned char ReadMem,
	unsigned char* ReadAdr,
	unsigned char ReadLen,
	unsigned char* Psd,
	unsigned char InAnt,
	unsigned char Scantime,
	unsigned char FastFlag,///////////////
	unsigned char* pEPCList,
	unsigned char* Ant,
	int* Totallen,
	int* CardNum,
	int FrmHandle);

UHFREADER_API int ReadData_JB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char ReadMem,
	unsigned char* WordPtr,
	unsigned char WordNum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int WriteData_JB(unsigned char* address,
	unsigned char* TagID,
	unsigned char WNum,
	unsigned char TNum,
	unsigned char WMem,
	unsigned char* WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int BlockErase_JB(unsigned char* address,
	unsigned char* EPC,
	unsigned char TNum,
	unsigned char EMem,
	unsigned char* WordPtr,
	unsigned char* ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int Lock_JB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char LockMem,
	unsigned char Cfg,
	unsigned char Action,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int KillTag_JB(unsigned char* address,
	unsigned char* TagID,
	unsigned char TNum,
	unsigned char* Killpwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode,
	int FrmHandle);

UHFREADER_API int SelectCMD(unsigned char* address,
	unsigned char ant,
	unsigned char Session,
	unsigned char Selaction,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char Truncate,
	int FrmHandle);
UHFREADER_API int RelayControll(unsigned char* address,
	unsigned char* RelayTime, int FrmHandle);

UHFREADER_API int Fd_InitRegfile(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_ReadReg(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* RegAddr,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_WriteReg(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* RegAddr,
	unsigned char* RegData,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_ReadMemory(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* StartAddr,
	unsigned char ReadLen,
	unsigned char* Password,
	unsigned char AuthType,
	unsigned char* AuthPwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_ExtReadMemory(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* StartAddr,
	unsigned char* ReadLen,
	unsigned char* Password,
	unsigned char AuthType,
	unsigned char* AuthPwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* RecvLen,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_WriteMemory(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* StartAddr,
	unsigned char WriteLen,
	unsigned char* WriteData,
	unsigned char* Password,
	unsigned char AuthType,
	unsigned char* AuthPwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_GetTemperature(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char MeaType,
	unsigned char ResultSel,
	unsigned char FieldChkEn,
	unsigned char EPStorageEn,
	unsigned char UserBlockAddr,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Temp,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_StartLogging(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* StartDelay,
	unsigned char* VdetStep,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_StopLogging(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char* StopPwd,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_OP_Mode_Chk(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char RefreshCfg,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* ModeStatus,
	int* Errorcode, int FrmHandle);


UHFREADER_API int Fd_LedCtr(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char LedCtrl,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fd_DeepSleep(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int SelectCmdWithCarrier(unsigned char* address,
	unsigned char ant,
	unsigned char Session,
	unsigned char Selaction,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char Truncate,
	unsigned char CarrierTime, int FrmHandle);
UHFREADER_API int CheckSense(unsigned char* sense);
UHFREADER_API float GetTemperature(unsigned char* sense, unsigned char* adj);
UHFREADER_API int SetProfile(unsigned char* address,
	unsigned char* Profile, int FrmHandle);

UHFREADER_API int SetReaderPwd(unsigned char* ComAdr,
	unsigned char* Password, int FrmHandle);

UHFREADER_API int GetReaderPwd(unsigned char* ComAdr,
	unsigned char* Password, int FrmHandle);

UHFREADER_API int GetBxTagTemperature(unsigned char* ComAdr,
	unsigned char ENum,
	unsigned char* EPC,
	unsigned char* TempData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int YL_GetTempData(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode, int FrmHandle);

UHFREADER_API int YL_LED_Controll(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char Mode,
	unsigned char CarrTime,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int ON_GetTempData(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* Data,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Fast_switch_ant_inventory(unsigned char* address, unsigned char AntA, unsigned char StayA,
	unsigned char AntB, unsigned char StayB,
	unsigned char AntC, unsigned char StayC,
	unsigned char AntD, unsigned char StayD,
	unsigned char Interval,
	unsigned char Repeat, int FrmHandle);

UHFREADER_API int KLW_LED_Controll(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char CarrTime,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int BX_LED_Controll(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char CarrTime,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int SwitchProtocol(unsigned char* address,
	unsigned char* protocol, int FrmHandle);

UHFREADER_API int ExtBlockWrite_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char WNum,
	unsigned char ENum,
	unsigned char Mem,
	unsigned char* WordPtr,
	unsigned char* Wdt,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int SetAntenna(unsigned char* ComAdr,
	unsigned char SetOnce,
	unsigned char AntCfg1,
	unsigned char AntCfg2,
	int FrmHandle);
UHFREADER_API int SetAntennaPower(unsigned char* address,
	unsigned char* PowerDbm, int length, int FrmHandle);

UHFREADER_API int GetAntennaPower(unsigned char* address,
	unsigned char* PowerDbm, int* length, int FrmHandle);

UHFREADER_API int SetDwellTime(unsigned char* address, unsigned char flag, unsigned char FCCOnTime, unsigned char S1Times, int FrmHandle);

UHFREADER_API int GetDwellTime(unsigned char* address, unsigned char* FCCOnTime, unsigned char* S1Times, int FrmHandle);

UHFREADER_API int SetCfgParameter(unsigned char* address, unsigned char opt, unsigned char cfgNo, unsigned char* cfgData, int len, int FrmHandle);
UHFREADER_API int GetCfgParameter(unsigned char* address, unsigned char cfgNo, unsigned char* cfgData, int* len, int FrmHandle);
UHFREADER_API int StartRead(unsigned char* address, unsigned char target, int FrmHandle);
UHFREADER_API int StopRead(unsigned char* address, int FrmHandle);
UHFREADER_API int SelectCMDByAntenna(unsigned char* address,
	int Antenna, unsigned char portNum,
	unsigned char Session,
	unsigned char Selaction,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char Truncate, int FrmHandle);
UHFREADER_API int SetCustomRegion(unsigned char* address, unsigned char FLAG, unsigned char freSpace, unsigned char freNum, unsigned char* freStart, int FrmHandle);
UHFREADER_API int GetCustomRegion(unsigned char* address, unsigned char* freSpace, unsigned char* freNum, unsigned char* freStart, int FrmHandle);
UHFREADER_API int SetCalibrationPowerType(unsigned char* address, unsigned char powerType, int FrmHandle);
UHFREADER_API int GetModuleDescribe(unsigned char* address, unsigned char* describeInfor, int FrmHandle);
UHFREADER_API int SetRegionType(unsigned char* address, unsigned char regionType, int FrmHandle);

UHFREADER_API int Find_epc_list_cfg(unsigned char* address, unsigned char opt, unsigned char CardNum, unsigned char* epc, int epclen, int FrmHandle);
UHFREADER_API int Find_epc_by_list(unsigned char* address, unsigned char Fixed_Q, int Antenna, int* CardNum, unsigned char* epc, int* epclen, int FrmHandle);
UHFREADER_API int SetTempSelect(unsigned char* address, unsigned char TempSelect, int FrmHandle);
UHFREADER_API int MutipleAntennaSwitch(unsigned char* address, unsigned char TargetAddr, unsigned char antenna, int FrmHandle);
UHFREADER_API int GetModuleDetails(unsigned char* address, unsigned char* Version, unsigned char* mType, unsigned char* Tr_Type, int FrmHandle);
UHFREADER_API int SetTriggerLinkageParam(unsigned char* address, unsigned char Action, unsigned char mode, unsigned char mtime, unsigned char RFU,
	unsigned char Union, unsigned char Condition1, unsigned char Condition2, int FrmHandle);
UHFREADER_API int GetTriggerLinkageParam(unsigned char* address, unsigned char Action, unsigned char* mode, unsigned char* mtime, unsigned char* RFU,
	unsigned char* Union, unsigned char* Condition1, unsigned char* Condition2, int FrmHandle);
UHFREADER_API int SelectCMDByMutipleAntenna(unsigned char* address,
	unsigned char* Antenna,
	unsigned char Session,
	unsigned char Selaction,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char Truncate, int FrmHandle);

UHFREADER_API int SetMacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int GetMacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int ResetReader(unsigned char* address, int FrmHandle);

UHFREADER_API int Protected_mode_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char enableflag,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	int* Errorcode, int FrmHandle);

UHFREADER_API int Authenticate_G2(unsigned char* address,
	unsigned char* EPC,
	unsigned char ENum,
	unsigned char sendRep,
	unsigned char increpLen,
	unsigned char CSI,
	unsigned char MsgLen,
	unsigned char* MsgData,
	unsigned char* Password,
	unsigned char MaskMem,
	unsigned char* MaskAdr,
	unsigned char MaskLen,
	unsigned char* MaskData,
	unsigned char* auth_rep_len,
	unsigned char* auth_rep_data,
	int* Errorcode, int FrmHandle);

UHFREADER_API int ExtGetRegion(unsigned char* address,
	unsigned char* Band,
	unsigned char* dmaxfre,
	unsigned char* dminfre, int FrmHandle);

UHFREADER_API int ExtSetRegion(unsigned char* address,
	unsigned char FLAG,
	unsigned char Band,
	unsigned char dmaxfre,
	unsigned char dminfre, int FrmHandle);

UHFREADER_API int SetGPOParam(unsigned char* address,
	unsigned char Enableflag,
	unsigned char ActiveTime, int FrmHandle);

UHFREADER_API int GetGPOParam(unsigned char* address,
	unsigned char* Enableflag,
	unsigned char* ActiveTime, int FrmHandle);


UHFREADER_API int SearchWIFI(unsigned char* address, unsigned char* APInfo, int* length, int* Count, int FrmHandle);

UHFREADER_API int SetRJ45MacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int GetRJ45MacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int GetWIFIMacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int GetBluetoothMacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int GetBleMacAddr(unsigned char* address, unsigned char* mac, int FrmHandle);
UHFREADER_API int RelaysControll(unsigned char* address, unsigned char num, unsigned char status, unsigned char ntime, int FrmHandle);

UHFREADER_API int ReadRJ45ConnectStatus(unsigned char* address, unsigned char* rj45state, unsigned char* localIP, unsigned char* subnet, unsigned char* gatewayIp, int FrmHandle);
UHFREADER_API int ReadWIFIConnectStatus(unsigned char* address, unsigned char* WIFIstate, unsigned char* localIP, unsigned char* subnet, unsigned char* gatewayIp, int FrmHandle);

UHFREADER_API int ChangeToUpdateMode(unsigned char* ComAdr, int FrmHandle);
UHFREADER_API int FwUpdate(unsigned char* ComAdr, unsigned char* SRFU, unsigned char* DATA, int FrmHandle);
UHFREADER_API int WriteBinData(unsigned char* ComAdr, unsigned char Index, unsigned char len, unsigned char* data, int FrmHandle);
UHFREADER_API int CheckCRC32(unsigned char* ComAdr, unsigned char* crc32, int FrmHandle);
UHFREADER_API int WriteMark(unsigned char* ComAdr, int FrmHandle);
UHFREADER_API int SetWieGandParam(unsigned char* ComAdr, unsigned char WgCfg, unsigned char DataInvl, unsigned char PulWidth, unsigned char PulsInvl, unsigned char OffsetAdr, int FrmHandle);
UHFREADER_API int GetWieGandParam(unsigned char* ComAdr, unsigned char* WgCfg, unsigned char* DataInvl, unsigned char* PulWidth, unsigned char* PulsInvl, unsigned char* OffsetAdr, int FrmHandle);
UHFREADER_API int SetFilterParam(unsigned char* ComAdr, unsigned char FilterTime, unsigned char MinReadCount, unsigned char MinRssi, int FrmHandle);
UHFREADER_API int GetFilterParam(unsigned char* ComAdr, unsigned char* FilterTime, unsigned char* MinReadCount, unsigned char* MinRssi, int FrmHandle);
UHFREADER_API int GetGPSInformation(unsigned char* ComAdr,
	unsigned char* NUM_SV,
	unsigned char* GPS_State,
	unsigned char* NorthSouth,
	unsigned char* Latitude_dd,
	unsigned char* Latitude_mm,
	unsigned char* Latitude_mmFraction,
	unsigned char* EastWest,
	unsigned char* Longitude_dd,
	unsigned char* Longitude_mm,
	unsigned char* Longitude_mmFraction,
	unsigned char* Date_Year,
	unsigned char* Date_Month,
	unsigned char* Date_Day,
	unsigned char* UTC_hh,
	unsigned char* UTC_mm,
	unsigned char* UTC_ss, int FrmHandle);

UHFREADER_API int Get4GConnectStatus(unsigned char* ComAdr, unsigned char* State4G, unsigned char* RSSI,
	unsigned char* IMEILen, unsigned char* IMEI,
	unsigned char* IMSILen, unsigned char* IMSI,
	unsigned char* ICCIDLen, unsigned char* ICCID, int FrmHandle);

UHFREADER_API int Set4GRemoteServerInformation(unsigned char* ComAdr,
	unsigned char ServerAddrLen, unsigned char* ServerAddr,
	int ServerPort, int FrmHandle);

UHFREADER_API int Get4GRemoteServerInformation(unsigned char* ComAdr,
	unsigned char* ServerAddrLen, unsigned char* ServerAddr,
	int* ServerPort, int FrmHandle);

UHFREADER_API int GetEx10InternalVersion(unsigned char* ComAdr, unsigned char* Version, unsigned char* type, int FrmHandle);

UHFREADER_API int ReadParameterTable(unsigned char* ComAdr, unsigned char ParemTab, unsigned char* PDat, unsigned char* ParamLen, int FrmHandle);

UHFREADER_API int WriteParameterTable(unsigned char* ComAdr, unsigned char ParemTab, unsigned char* PDat, unsigned int PDatLen, int FrmHandle);

UHFREADER_API int OverwriteFactoryDefaultParameterTable(unsigned char* ComAdr, int FrmHandle);

UHFREADER_API int RestoreFactoryDefaultParameterTable(unsigned char* ComAdr, int FrmHandle);

UHFREADER_API int ClearAllParameters(unsigned char* ComAdr, unsigned char Opt, int FrmHandle);

//SetExtProfile
UHFREADER_API int SetExtProfile(unsigned char* ComAdr, unsigned char Opt, int* Profile, int FrmHandle);

//GetEx10Version
UHFREADER_API int GetEx10Version(unsigned char* ComAdr, unsigned char* TVersion, unsigned char* Ex10Type, int FrmHandle);



#endif


