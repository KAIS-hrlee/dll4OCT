using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Xml.Linq;

namespace OctEngine_Ascan.Hardware
{
    /// <summary>
    /// Teledyne e2v OctoPlus USB3 (CamCmosOctUsb3.dll) 표준 EMVA GenTL C API 바인딩
    /// </summary>
    internal static class GenTlNative
    {
        public const string DllName = "GenTlCamCmosOctUsb3.cti";

        // GenTL Error Codes
        public const int GC_ERR_SUCCESS = 0;
        public const int GC_ERR_TIMEOUT = -1011;
        public const int GC_ERR_ABORT = -1012;

        // Infinite constant (UINT64_MAX)
        public const ulong GENTL_INFINITE = 0xFFFFFFFFFFFFFFFFUL;

        // DEVICE_ACCESS_FLAGS
        public const int DEVICE_ACCESS_CONTROL = 3;
        public const int DEVICE_ACCESS_EXCLUSIVE = 4;

        // ACQ_START_FLAGS & ACQ_STOP_FLAGS
        public const int ACQ_START_FLAGS_DEFAULT = 0;
        public const int ACQ_STOP_FLAGS_DEFAULT = 0;
        public const int ACQ_STOP_FLAGS_KILL = 1;

        // ACQ_QUEUE_TYPE
        public const int ACQ_QUEUE_INPUT_TO_OUTPUT = 0;
        public const int ACQ_QUEUE_OUTPUT_DISCARD = 1;
        public const int ACQ_QUEUE_ALL_TO_INPUT = 2;
        public const int ACQ_QUEUE_UNQUEUED_TO_INPUT = 3;
        public const int ACQ_QUEUE_ALL_DISCARD = 4;

        // EVENT_TYPE
        public const int EVENT_NEW_BUFFER = 1;

        // STREAM_INFO_CMD
        public const int STREAM_INFO_PAYLOAD_SIZE = 7;

        // BUFFER_INFO_CMD
        public const int BUFFER_INFO_BASE = 0;
        public const int BUFFER_INFO_SIZE = 1;
        public const int BUFFER_INFO_IS_INCOMPLETE = 7;
        public const int BUFFER_INFO_SIZE_FILLED = 9;

        // URL_INFO_CMD
        public const int URL_INFO_URL = 0;
        public const int URL_INFO_FILE_REGISTER_ADDRESS = 7;
        public const int URL_INFO_FILE_SIZE = 8;

        [StructLayout(LayoutKind.Sequential, Pack = 1)]
        public struct EventNewBufferData
        {
            public IntPtr BufferHandle;
            public IntPtr UserPointer;
        }

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCInitLib();

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCCloseLib();

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCGetLastError(out int piErrorCode, byte[] sErrText, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLOpen(out IntPtr phTL);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLClose(IntPtr hTL);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLUpdateInterfaceList(IntPtr hTL, out byte pbChanged, ulong iTimeout);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLGetNumInterfaces(IntPtr hTL, out uint piNumIfaces);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLGetInterfaceID(IntPtr hTL, uint iIndex, byte[] sID, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int TLOpenInterface(IntPtr hTL, [MarshalAs(UnmanagedType.LPStr)] string sID, out IntPtr phIface);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int IFClose(IntPtr hIface);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int IFUpdateDeviceList(IntPtr hIface, out byte pbChanged, ulong iTimeout);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int IFGetNumDevices(IntPtr hIface, out uint piNumDevices);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int IFGetDeviceID(IntPtr hIface, uint iIndex, byte[] sID, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int IFOpenDevice(IntPtr hIface, [MarshalAs(UnmanagedType.LPStr)] string sDeviceID, int iOpenFlags, out IntPtr phDevice);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DevClose(IntPtr hDevice);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DevGetPort(IntPtr hDevice, out IntPtr phRemoteDevice);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DevGetNumDataStreams(IntPtr hDevice, out uint piNumDataStreams);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DevGetDataStreamID(IntPtr hDevice, uint iIndex, byte[] sDataStreamID, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DevOpenDataStream(IntPtr hDevice, [MarshalAs(UnmanagedType.LPStr)] string sDataStreamID, out IntPtr phDataStream);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSClose(IntPtr hDataStream);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "DSGetInfo")]
        public static extern int DSGetInfoUInt64(IntPtr hDataStream, int iInfoCmd, out int piType, out ulong pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSAllocAndAnnounceBuffer(IntPtr hDataStream, ulong iSize, IntPtr pPrivate, out IntPtr phBuffer);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSRevokeBuffer(IntPtr hDataStream, IntPtr hBuffer, out IntPtr pBuffer, out IntPtr pPrivate);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSQueueBuffer(IntPtr hDataStream, IntPtr hBuffer);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSFlushQueue(IntPtr hDataStream, int iOperation);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSStartAcquisition(IntPtr hDataStream, int iStartFlags, ulong iNumToAcquire);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int DSStopAcquisition(IntPtr hDataStream, int iStopFlags);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "DSGetBufferInfo")]
        public static extern int DSGetBufferInfoPtr(IntPtr hDataStream, IntPtr hBuffer, int iInfoCmd, out int piType, out IntPtr pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "DSGetBufferInfo")]
        public static extern int DSGetBufferInfoUInt64(IntPtr hDataStream, IntPtr hBuffer, int iInfoCmd, out int piType, out ulong pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "DSGetBufferInfo")]
        public static extern int DSGetBufferInfoBool8(IntPtr hDataStream, IntPtr hBuffer, int iInfoCmd, out int piType, out byte pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCRegisterEvent(IntPtr hEventSrc, int iEventID, out IntPtr phEvent);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCUnregisterEvent(IntPtr hEventSrc, int iEventID);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int EventGetData(IntPtr hEvent, out EventNewBufferData pBuffer, ref ulong piSize, ulong iTimeout);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int EventFlush(IntPtr hEvent);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int EventKill(IntPtr hEvent);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCGetNumPortURLs(IntPtr hPort, out uint piNumURLs);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "GCGetPortURLInfo")]
        public static extern int GCGetPortURLInfoString(IntPtr hPort, uint iURLIndex, int iInfoCmd, out int piType, byte[] pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall, EntryPoint = "GCGetPortURLInfo")]
        public static extern int GCGetPortURLInfoUInt64(IntPtr hPort, uint iURLIndex, int iInfoCmd, out int piType, out ulong pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCGetPortURL(IntPtr hPort, byte[] sURL, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCReadPort(IntPtr hPort, ulong iAddress, byte[] pBuffer, ref ulong piSize);

        [DllImport(DllName, CallingConvention = CallingConvention.StdCall)]
        public static extern int GCWritePort(IntPtr hPort, ulong iAddress, byte[] pBuffer, ref ulong piSize);

        public static string DescribeLastError(int fallbackCode)
        {
            try
            {
                ulong size = 512;
                byte[] buf = new byte[size];
                if (GCGetLastError(out int code, buf, ref size) == GC_ERR_SUCCESS)
                    return $"({code}) {DecodeCString(buf, size)}";
            }
            catch { }
            return $"({fallbackCode})";
        }

        public static string DecodeCString(byte[] buffer, ulong reportedSize)
        {
            if (buffer == null || buffer.Length == 0) return string.Empty;
            int maxLen = (int)Math.Min((ulong)buffer.Length, reportedSize);
            int nullIdx = Array.IndexOf(buffer, (byte)0, 0, maxLen);
            int len = nullIdx >= 0 ? nullIdx : maxLen;
            return Encoding.ASCII.GetString(buffer, 0, len).Trim();
        }
    }

    /// <summary>
    /// 외부 C++ GenApi 의존성 없이 카메라 포트(DevGetPort)에서 직접 내장 GenICam XML을 추출·해석하여
    /// 노출, 라인레이트, 트리거, 수집 명령 레지스터를 제어하는 경량 노드맵
    /// </summary>
    internal sealed class GenICamPortMap
    {
        private readonly IntPtr _portHandle;
        private readonly Dictionary<string, XElement> _nodes = new Dictionary<string, XElement>(StringComparer.OrdinalIgnoreCase);
        private bool _defaultLittleEndian = true; // USB3 Vision 기본값 LittleEndian

        public bool IsXmlLoaded => _nodes.Count > 0;

        private GenICamPortMap(IntPtr portHandle)
        {
            _portHandle = portHandle;
        }

        public static GenICamPortMap LoadFromRemotePort(IntPtr remotePortHandle, string dumpXmlPath = null)
        {
            var map = new GenICamPortMap(remotePortHandle);
            try
            {
                string xmlText = ExtractXmlFromPort(remotePortHandle);
                if (string.IsNullOrWhiteSpace(xmlText))
                    return map;

                if (!string.IsNullOrWhiteSpace(dumpXmlPath) && !File.Exists(dumpXmlPath))
                {
                    try { File.WriteAllText(dumpXmlPath, xmlText, Encoding.UTF8); } catch { }
                }

                XDocument doc = XDocument.Parse(xmlText);
                XElement root = doc.Root;
                if (root != null)
                {
                    string rootEndian = GetAttrOrChild(root, "Endianess") ?? GetAttrOrChild(root, "Endianness");
                    if (!string.IsNullOrEmpty(rootEndian))
                        map._defaultLittleEndian = !rootEndian.Equals("BigEndian", StringComparison.OrdinalIgnoreCase);

                    foreach (XElement elem in root.Descendants())
                    {
                        string name = elem.Attribute("Name")?.Value;
                        if (!string.IsNullOrWhiteSpace(name) && !map._nodes.ContainsKey(name))
                        {
                            map._nodes[name] = elem;
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Spectrometer GenICam] XML parse warning: {ex.Message}");
            }
            return map;
        }

        public bool HasNode(string name) => !string.IsNullOrEmpty(name) && _nodes.ContainsKey(name);

        public string GetNodeUnit(string name)
        {
            if (!_nodes.TryGetValue(name, out XElement node)) return string.Empty;
            return GetChildText(node, "Unit") ?? string.Empty;
        }

        public bool TryGetInteger(string name, out long value, int depth = 0)
        {
            value = 0;
            if (depth > 8 || !_nodes.TryGetValue(name, out XElement node)) return false;

            string type = node.Name.LocalName;
            if (type.Equals("Integer", StringComparison.OrdinalIgnoreCase))
            {
                string valStr = GetChildText(node, "Value");
                if (TryParseLong(valStr, out value)) return true;

                string pVal = GetChildText(node, "pValue");
                return !string.IsNullOrEmpty(pVal) && TryGetInteger(pVal, out value, depth + 1);
            }

            if (type.Equals("IntReg", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryResolveAddressAndLength(node, depth, out ulong addr, out int len, out bool littleEndian))
                    return false;
                return TryReadIntBytes(addr, len, littleEndian, out value);
            }

            if (type.Equals("MaskedIntReg", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryResolveAddressAndLength(node, depth, out ulong addr, out int len, out bool littleEndian))
                    return false;
                if (!TryReadIntBytes(addr, len, littleEndian, out long raw))
                    return false;

                GetBitMask(node, len, littleEndian, out int shift, out ulong mask);
                value = (long)(((ulong)raw & mask) >> shift);
                return true;
            }

            if (type.Equals("IntSwissKnife", StringComparison.OrdinalIgnoreCase) ||
                type.Equals("SwissKnife", StringComparison.OrdinalIgnoreCase))
            {
                if (TryEvaluateNodeFormula(node, "Formula", 0.0, depth, out double res))
                {
                    value = (long)Math.Round(res);
                    return true;
                }
            }

            return false;
        }

        public bool TrySetInteger(string name, long value, int depth = 0)
        {
            if (depth > 8 || !_nodes.TryGetValue(name, out XElement node)) return false;

            string type = node.Name.LocalName;
            if (type.Equals("Integer", StringComparison.OrdinalIgnoreCase))
            {
                string pVal = GetChildText(node, "pValue");
                return !string.IsNullOrEmpty(pVal) && TrySetInteger(pVal, value, depth + 1);
            }

            if (type.Equals("IntReg", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryResolveAddressAndLength(node, depth, out ulong addr, out int len, out bool littleEndian))
                    return false;
                return TryWriteIntBytes(addr, len, littleEndian, value);
            }

            if (type.Equals("MaskedIntReg", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryResolveAddressAndLength(node, depth, out ulong addr, out int len, out bool littleEndian))
                    return false;
                if (!TryReadIntBytes(addr, len, littleEndian, out long currentRaw))
                    return false;

                GetBitMask(node, len, littleEndian, out int shift, out ulong mask);
                ulong updated = ((ulong)currentRaw & ~mask) | (((ulong)value << shift) & mask);
                return TryWriteIntBytes(addr, len, littleEndian, (long)updated);
            }

            return false;
        }

        public bool TrySetFloat(string name, double value, int depth = 0)
        {
            if (depth > 8 || !_nodes.TryGetValue(name, out XElement node)) return false;

            string type = node.Name.LocalName;
            if (type.Equals("Float", StringComparison.OrdinalIgnoreCase))
            {
                string pVal = GetChildText(node, "pValue");
                if (string.IsNullOrEmpty(pVal)) return false;
                return TrySetFloat(pVal, value, depth + 1) || TrySetInteger(pVal, (long)Math.Round(value), depth + 1);
            }

            if (type.Equals("FloatReg", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryResolveAddressAndLength(node, depth, out ulong addr, out int len, out bool littleEndian))
                    return false;

                byte[] bytes = len == 8 ? BitConverter.GetBytes(value) : BitConverter.GetBytes((float)value);
                if (BitConverter.IsLittleEndian != littleEndian) Array.Reverse(bytes);
                return WritePortRaw(addr, bytes);
            }

            if (type.Equals("Converter", StringComparison.OrdinalIgnoreCase) ||
                type.Equals("IntConverter", StringComparison.OrdinalIgnoreCase))
            {
                string pVal = GetChildText(node, "pValue");
                if (string.IsNullOrEmpty(pVal)) return false;

                if (!TryEvaluateNodeFormula(node, "FormulaTo", value, depth, out double converted))
                    return false;

                return TrySetFloat(pVal, converted, depth + 1) ||
                       TrySetInteger(pVal, (long)Math.Round(converted), depth + 1);
            }

            if (type.Equals("Integer", StringComparison.OrdinalIgnoreCase) ||
                type.Equals("IntReg", StringComparison.OrdinalIgnoreCase) ||
                type.Equals("MaskedIntReg", StringComparison.OrdinalIgnoreCase))
            {
                return TrySetInteger(name, (long)Math.Round(value), depth + 1);
            }

            return false;
        }

        public bool TrySetEnum(string name, params string[] candidateEntryNames)
        {
            if (!_nodes.TryGetValue(name, out XElement node)) return false;
            if (!node.Name.LocalName.Equals("Enumeration", StringComparison.OrdinalIgnoreCase)) return false;

            string pVal = GetChildText(node, "pValue");
            if (string.IsNullOrEmpty(pVal)) return false;

            var entries = node.Elements().Where(e => e.Name.LocalName.Equals("EnumEntry", StringComparison.OrdinalIgnoreCase)).ToList();
            foreach (string candidate in candidateEntryNames)
            {
                if (string.IsNullOrWhiteSpace(candidate)) continue;

                XElement match = entries.FirstOrDefault(e =>
                    string.Equals(e.Attribute("Name")?.Value, candidate, StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(GetChildText(e, "Symbolic"), candidate, StringComparison.OrdinalIgnoreCase));

                if (match != null)
                {
                    string rawVal = GetChildText(match, "Value") ?? GetChildText(match, "NumericValue");
                    if (TryParseLong(rawVal, out long enumInt))
                    {
                        return TrySetInteger(pVal, enumInt);
                    }
                }
            }
            return false;
        }

        public bool TryExecuteCommand(string name)
        {
            if (!_nodes.TryGetValue(name, out XElement node)) return false;
            if (!node.Name.LocalName.Equals("Command", StringComparison.OrdinalIgnoreCase)) return false;

            string pVal = GetChildText(node, "pValue");
            if (string.IsNullOrEmpty(pVal)) return false;

            long cmdVal = 1;
            string cmdStr = GetChildText(node, "CommandValue");
            if (!string.IsNullOrEmpty(cmdStr) && TryParseLong(cmdStr, out long parsed))
            {
                cmdVal = parsed;
            }
            else
            {
                string pCmd = GetChildText(node, "pCommandValue");
                if (!string.IsNullOrEmpty(pCmd) && TryGetInteger(pCmd, out long refVal))
                    cmdVal = refVal;
            }

            return TrySetInteger(pVal, cmdVal);
        }

        public bool ReadPortRaw(ulong address, byte[] buffer)
        {
            ulong size = (ulong)buffer.Length;
            return GenTlNative.GCReadPort(_portHandle, address, buffer, ref size) == GenTlNative.GC_ERR_SUCCESS;
        }

        public bool WritePortRaw(ulong address, byte[] buffer)
        {
            ulong size = (ulong)buffer.Length;
            return GenTlNative.GCWritePort(_portHandle, address, buffer, ref size) == GenTlNative.GC_ERR_SUCCESS;
        }

        #region Internal XML & Register Helpers

        private static string ExtractXmlFromPort(IntPtr portHandle)
        {
            string url = QueryFirstPortUrl(portHandle, out ulong directAddr, out ulong directSize);
            byte[] rawPayload = null;

            if (directSize > 0)
            {
                rawPayload = new byte[directSize];
                ulong readSize = directSize;
                if (GenTlNative.GCReadPort(portHandle, directAddr, rawPayload, ref readSize) != GenTlNative.GC_ERR_SUCCESS)
                    rawPayload = null;
            }

            if (rawPayload == null && !string.IsNullOrWhiteSpace(url))
            {
                // 예: "local:///OctoPlus.zip;F0F00000;3A2C?SchemaVersion=1.1.0" 또는 "file:///C:/.../cam.xml"
                string cleanUrl = url.Split('?')[0].Trim();
                if (cleanUrl.StartsWith("file:", StringComparison.OrdinalIgnoreCase))
                {
                    string filePath = new Uri(cleanUrl).LocalPath;
                    if (File.Exists(filePath))
                        rawPayload = File.ReadAllBytes(filePath);
                }
                else if (cleanUrl.StartsWith("local:", StringComparison.OrdinalIgnoreCase))
                {
                    string[] parts = cleanUrl.Split(';');
                    if (parts.Length >= 3 &&
                        TryParseHexOrDecUlong(parts[1], out ulong addr) &&
                        TryParseHexOrDecUlong(parts[2], out ulong len) && len > 0)
                    {
                        rawPayload = new byte[len];
                        ulong readSize = len;
                        if (GenTlNative.GCReadPort(portHandle, addr, rawPayload, ref readSize) != GenTlNative.GC_ERR_SUCCESS)
                            rawPayload = null;
                    }
                }
            }

            if (rawPayload == null || rawPayload.Length < 4)
                return null;

            // PK (0x50, 0x4B) ZIP 헤더 감지 시 메모리 내 압축 해제
            if (rawPayload[0] == 0x50 && rawPayload[1] == 0x4B)
            {
                using (var ms = new MemoryStream(rawPayload))
                using (var archive = new ZipArchive(ms, ZipArchiveMode.Read))
                {
                    ZipArchiveEntry xmlEntry = archive.Entries.FirstOrDefault(e =>
                        e.Name.EndsWith(".xml", StringComparison.OrdinalIgnoreCase)) ?? archive.Entries.FirstOrDefault();

                    if (xmlEntry != null)
                    {
                        using (var sr = new StreamReader(xmlEntry.Open(), Encoding.UTF8, true))
                            return sr.ReadToEnd();
                    }
                }
            }

            int nullTerm = Array.IndexOf(rawPayload, (byte)0);
            int validLen = nullTerm >= 0 ? nullTerm : rawPayload.Length;
            return Encoding.UTF8.GetString(rawPayload, 0, validLen).Trim();
        }

        private static string QueryFirstPortUrl(IntPtr portHandle, out ulong regAddr, out ulong regSize)
        {
            regAddr = 0;
            regSize = 0;

            if (GenTlNative.GCGetNumPortURLs(portHandle, out uint numUrls) == GenTlNative.GC_ERR_SUCCESS && numUrls > 0)
            {
                ulong u64Size = sizeof(ulong);
                GenTlNative.GCGetPortURLInfoUInt64(portHandle, 0, GenTlNative.URL_INFO_FILE_REGISTER_ADDRESS, out _, out regAddr, ref u64Size);
                u64Size = sizeof(ulong);
                GenTlNative.GCGetPortURLInfoUInt64(portHandle, 0, GenTlNative.URL_INFO_FILE_SIZE, out _, out regSize, ref u64Size);

                ulong strSize = 0;
                GenTlNative.GCGetPortURLInfoString(portHandle, 0, GenTlNative.URL_INFO_URL, out _, null, ref strSize);
                if (strSize > 0)
                {
                    byte[] buf = new byte[strSize];
                    if (GenTlNative.GCGetPortURLInfoString(portHandle, 0, GenTlNative.URL_INFO_URL, out _, buf, ref strSize) == GenTlNative.GC_ERR_SUCCESS)
                        return GenTlNative.DecodeCString(buf, strSize);
                }
            }

            ulong legacySize = 512;
            byte[] legacyBuf = new byte[legacySize];
            if (GenTlNative.GCGetPortURL(portHandle, legacyBuf, ref legacySize) == GenTlNative.GC_ERR_SUCCESS)
                return GenTlNative.DecodeCString(legacyBuf, legacySize);

            return string.Empty;
        }

        private bool TryResolveAddressAndLength(XElement regNode, int depth, out ulong address, out int length, out bool littleEndian)
        {
            address = 0;
            length = 4;
            littleEndian = _defaultLittleEndian;

            string endianStr = GetChildText(regNode, "Endianess") ?? GetChildText(regNode, "Endianness");
            if (!string.IsNullOrEmpty(endianStr))
                littleEndian = !endianStr.Equals("BigEndian", StringComparison.OrdinalIgnoreCase);

            string lenStr = GetChildText(regNode, "Length");
            if (TryParseLong(lenStr, out long parsedLen) && parsedLen > 0)
            {
                length = (int)parsedLen;
            }
            else
            {
                string pLen = GetChildText(regNode, "pLength");
                if (!string.IsNullOrEmpty(pLen) && TryGetInteger(pLen, out long refLen, depth + 1) && refLen > 0)
                    length = (int)refLen;
            }

            bool hasAddr = false;
            foreach (XElement child in regNode.Elements())
            {
                string cname = child.Name.LocalName;
                if (cname.Equals("Address", StringComparison.OrdinalIgnoreCase) && TryParseLong(child.Value, out long a))
                {
                    address += (ulong)a;
                    hasAddr = true;
                }
                else if (cname.Equals("pAddress", StringComparison.OrdinalIgnoreCase) &&
                         TryGetInteger(child.Value.Trim(), out long pa, depth + 1))
                {
                    address += (ulong)pa;
                    hasAddr = true;
                }
                else if (cname.Equals("IntSwissKnife", StringComparison.OrdinalIgnoreCase) &&
                         TryEvaluateNodeFormula(child, "Formula", 0.0, depth + 1, out double sk))
                {
                    address += (ulong)(long)Math.Round(sk);
                    hasAddr = true;
                }
            }
            return hasAddr;
        }

        private static void GetBitMask(XElement node, int byteLength, bool littleEndian, out int shift, out ulong mask)
        {
            int totalBits = byteLength * 8;
            string bitStr = GetChildText(node, "Bit");
            int lsb = 0, msb = totalBits - 1;

            if (TryParseLong(bitStr, out long singleBit))
            {
                if (littleEndian)
                {
                    shift = (int)singleBit;
                }
                else
                {
                    shift = (totalBits - 1) - (int)singleBit;
                }
                mask = 1UL << shift;
                return;
            }

            string lsbStr = GetChildText(node, "LSB");
            string msbStr = GetChildText(node, "MSB");
            if (TryParseLong(lsbStr, out long pLsb)) lsb = (int)pLsb;
            if (TryParseLong(msbStr, out long pMsb)) msb = (int)pMsb;

            int lowBit, highBit;
            if (littleEndian)
            {
                lowBit = Math.Min(lsb, msb);
                highBit = Math.Max(lsb, msb);
            }
            else
            {
                int b1 = (totalBits - 1) - lsb;
                int b2 = (totalBits - 1) - msb;
                lowBit = Math.Min(b1, b2);
                highBit = Math.Max(b1, b2);
            }

            int width = Math.Max(1, Math.Min(64, highBit - lowBit + 1));
            shift = Math.Max(0, lowBit);
            mask = width >= 64 ? ulong.MaxValue : (((1UL << width) - 1UL) << shift);
        }

        private bool TryReadIntBytes(ulong addr, int length, bool littleEndian, out long value)
        {
            value = 0;
            byte[] buf = new byte[length];
            if (!ReadPortRaw(addr, buf)) return false;

            if (BitConverter.IsLittleEndian != littleEndian)
                Array.Reverse(buf);

            if (length == 1) value = buf[0];
            else if (length == 2) value = BitConverter.ToUInt16(buf, 0);
            else if (length == 4) value = BitConverter.ToUInt32(buf, 0);
            else if (length >= 8) value = BitConverter.ToInt64(buf, 0);
            return true;
        }

        private bool TryWriteIntBytes(ulong addr, int length, bool littleEndian, long value)
        {
            byte[] full = BitConverter.GetBytes(value); // 호스트(x64)는 LittleEndian
            byte[] buf = new byte[length];
            Buffer.BlockCopy(full, 0, buf, 0, Math.Min(length, full.Length));

            if (!littleEndian)
                Array.Reverse(buf);

            return WritePortRaw(addr, buf);
        }

        private bool TryEvaluateNodeFormula(XElement node, string formulaTagName, double fromVal, int depth, out double result)
        {
            result = 0.0;
            string expr = GetChildText(node, formulaTagName);
            if (string.IsNullOrWhiteSpace(expr)) return false;

            var vars = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase)
            {
                ["FROM"] = fromVal
            };

            foreach (XElement pVar in node.Elements().Where(e => e.Name.LocalName.Equals("pVariable", StringComparison.OrdinalIgnoreCase)))
            {
                string varName = pVar.Attribute("Name")?.Value;
                string targetNode = pVar.Value?.Trim();
                if (!string.IsNullOrEmpty(varName) && !string.IsNullOrEmpty(targetNode))
                {
                    if (TryGetInteger(targetNode, out long iv, depth + 1))
                        vars[varName] = iv;
                }
            }

            try
            {
                var parser = new SimpleFormulaParser(expr, vars);
                result = parser.Parse();
                return !double.IsNaN(result) && !double.IsInfinity(result);
            }
            catch
            {
                return false;
            }
        }

        private static string GetAttrOrChild(XElement elem, string localName)
        {
            return elem.Attribute(localName)?.Value ?? GetChildText(elem, localName);
        }

        private static string GetChildText(XElement elem, string localName)
        {
            return elem.Elements().FirstOrDefault(e => e.Name.LocalName.Equals(localName, StringComparison.OrdinalIgnoreCase))?.Value?.Trim();
        }

        private static bool TryParseLong(string text, out long val)
        {
            val = 0;
            if (string.IsNullOrWhiteSpace(text)) return false;
            text = text.Trim();
            if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
                return long.TryParse(text.Substring(2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out val);
            return long.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out val);
        }

        private static bool TryParseHexOrDecUlong(string text, out ulong val)
        {
            val = 0;
            if (string.IsNullOrWhiteSpace(text)) return false;
            text = text.Trim();
            if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
                text = text.Substring(2);
            return ulong.TryParse(text, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out val) ||
                   ulong.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out val);
        }

        /// <summary>
        /// GenICam Converter / SwissKnife 기본 사칙연산 수식 계산기 (+, -, *, /, ^, 괄호, 변수 치환)
        /// </summary>
        private sealed class SimpleFormulaParser
        {
            private readonly string _s;
            private readonly Dictionary<string, double> _vars;
            private int _pos;

            public SimpleFormulaParser(string expr, Dictionary<string, double> vars)
            {
                _s = expr;
                _vars = vars;
            }

            public double Parse()
            {
                double v = ParseAddSub();
                return v;
            }

            private void SkipWs()
            {
                while (_pos < _s.Length && char.IsWhiteSpace(_s[_pos])) _pos++;
            }

            private double ParseAddSub()
            {
                double left = ParseMulDiv();
                while (true)
                {
                    SkipWs();
                    if (_pos >= _s.Length) break;
                    char c = _s[_pos];
                    if (c != '+' && c != '-') break;
                    _pos++;
                    double right = ParseMulDiv();
                    left = (c == '+') ? (left + right) : (left - right);
                }
                return left;
            }

            private double ParseMulDiv()
            {
                double left = ParsePower();
                while (true)
                {
                    SkipWs();
                    if (_pos >= _s.Length) break;
                    char c = _s[_pos];
                    if (c != '*' && c != '/') break;
                    _pos++;
                    double right = ParsePower();
                    left = (c == '*') ? (left * right) : (left / right);
                }
                return left;
            }

            private double ParsePower()
            {
                double left = ParseUnary();
                SkipWs();
                if (_pos < _s.Length && (_s[_pos] == '^' || (_pos + 1 < _s.Length && _s[_pos] == '*' && _s[_pos + 1] == '*')))
                {
                    _pos += (_s[_pos] == '^') ? 1 : 2;
                    double right = ParseUnary();
                    left = Math.Pow(left, right);
                }
                return left;
            }

            private double ParseUnary()
            {
                SkipWs();
                if (_pos < _s.Length && _s[_pos] == '+') { _pos++; return ParseUnary(); }
                if (_pos < _s.Length && _s[_pos] == '-') { _pos++; return -ParseUnary(); }
                return ParsePrimary();
            }

            private double ParsePrimary()
            {
                SkipWs();
                if (_pos < _s.Length && _s[_pos] == '(')
                {
                    _pos++;
                    double val = ParseAddSub();
                    SkipWs();
                    if (_pos < _s.Length && _s[_pos] == ')') _pos++;
                    return val;
                }

                int start = _pos;
                if (_pos + 1 < _s.Length && _s[_pos] == '0' && (_s[_pos + 1] == 'x' || _s[_pos + 1] == 'X'))
                {
                    _pos += 2;
                    int hexStart = _pos;
                    while (_pos < _s.Length && Uri.IsHexDigit(_s[_pos])) _pos++;
                    ulong hv = ulong.Parse(_s.Substring(hexStart, _pos - hexStart), NumberStyles.HexNumber, CultureInfo.InvariantCulture);
                    return hv;
                }

                if (_pos < _s.Length && (char.IsDigit(_s[_pos]) || _s[_pos] == '.'))
                {
                    while (_pos < _s.Length && (char.IsDigit(_s[_pos]) || _s[_pos] == '.' || _s[_pos] == 'e' || _s[_pos] == 'E' ||
                           ((_s[_pos] == '+' || _s[_pos] == '-') && (_s[_pos - 1] == 'e' || _s[_pos - 1] == 'E'))))
                    {
                        _pos++;
                    }
                    return double.Parse(_s.Substring(start, _pos - start), NumberStyles.Float, CultureInfo.InvariantCulture);
                }

                while (_pos < _s.Length && (char.IsLetterOrDigit(_s[_pos]) || _s[_pos] == '_')) _pos++;
                string ident = _s.Substring(start, _pos - start);

                SkipWs();
                if (_pos < _s.Length && _s[_pos] == '(')
                {
                    _pos++;
                    double arg = ParseAddSub();
                    SkipWs();
                    if (_pos < _s.Length && _s[_pos] == ')') _pos++;

                    if (ident.Equals("FLOOR", StringComparison.OrdinalIgnoreCase)) return Math.Floor(arg);
                    if (ident.Equals("CEIL", StringComparison.OrdinalIgnoreCase)) return Math.Ceiling(arg);
                    if (ident.Equals("ROUND", StringComparison.OrdinalIgnoreCase)) return Math.Round(arg);
                    if (ident.Equals("TRUNC", StringComparison.OrdinalIgnoreCase)) return Math.Truncate(arg);
                    if (ident.Equals("ABS", StringComparison.OrdinalIgnoreCase)) return Math.Abs(arg);
                    return arg;
                }

                if (_vars.TryGetValue(ident, out double v)) return v;
                if (ident.Equals("PI", StringComparison.OrdinalIgnoreCase)) return Math.PI;
                return 0.0;
            }
        }

        #endregion
    }
}