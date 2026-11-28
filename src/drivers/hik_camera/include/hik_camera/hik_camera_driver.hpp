#pragma once

#include <cstdint>
#include <cstring>
#include <string>

#include <opencv2/core.hpp>

#include "MvCameraControl.h"

namespace srm_radar
{
    /* ----------------海康相机参数配置结构体---------------- */
    struct CameraConfig
    {
        std::string camera_sn = "DA8419510";
        bool apply_camera_params = true;
        std::string mfs_path = "";
        bool auto_exposure = false;
        double exposure_us = 8000.0;
        bool auto_gain = false;
        double gain_db = 6.0;
        bool auto_wb = true;
        bool fps_enable = true;
        double fps = 30.0;
        uint32_t image_node_num = 4;
    };

    /* ----------------海康 MVS SDK 底层驱动封装类---------------- */
    class HikCameraDriver
    {
    public:
        HikCameraDriver()
        {
            sdk_ready_ = (MV_CC_Initialize() == MV_OK);
        }

        ~HikCameraDriver()
        {
            close_camera();
            if (sdk_ready_)
            {
                MV_CC_Finalize();
                sdk_ready_ = false;
            }
        }

        HikCameraDriver(const HikCameraDriver&) = delete;
        HikCameraDriver& operator=(const HikCameraDriver&) = delete;

        /* ----------------枚举并按序列号打开相机、配置参数与启动取流---------------- */
        bool open_camera(const CameraConfig& cfg, std::string& info_out)
        {
            if (sdk_ready_ == false)
            {
                info_out = "MVS SDK initialize failed";
                return false;
            }

            close_camera();

            MV_CC_DEVICE_INFO_LIST dev_list{};
            int ret = MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &dev_list);
            if (ret == MV_OK)
            {
                if (dev_list.nDeviceNum == 0)
                {
                    info_out = "No Hikvision camera detected";
                    return false;
                }
            }
            else
            {
                info_out = "MV_CC_EnumDevices failed";
                return false;
            }

            /* ----------------匹配目标序列号或默认选第 0 台---------------- */
            int target_idx = -1;
            std::string matched_sn;
            for (unsigned int i = 0; i < dev_list.nDeviceNum; ++i)
            {
                MV_CC_DEVICE_INFO* dev = dev_list.pDeviceInfo[i];
                if (dev == nullptr)
                {
                    continue;
                }

                std::string sn = extract_serial(dev);
                if (cfg.camera_sn.empty() || sn == cfg.camera_sn)
                {
                    target_idx = static_cast<int>(i);
                    matched_sn = sn;
                    break;
                }
            }

            if (target_idx < 0)
            {
                info_out = "Target camera SN not found: " + cfg.camera_sn;
                return false;
            }

            MV_CC_DEVICE_INFO* selected = dev_list.pDeviceInfo[target_idx];

            /* ----------------创建句柄并独占打开设备---------------- */
            if (MV_CC_CreateHandle(&handle_, selected) == MV_OK)
            {
                if (MV_CC_OpenDevice(handle_) == MV_OK)
                {
                    is_open_ = true;
                }
                else
                {
                    close_camera();
                    info_out = "MV_CC_OpenDevice failed for SN=" + matched_sn;
                    return false;
                }
            }
            else
            {
                handle_ = nullptr;
                info_out = "MV_CC_CreateHandle failed for SN=" + matched_sn;
                return false;
            }

            /* ----------------网口相机自动探测最佳数据包大小---------------- */
            if (selected->nTLayerType == MV_GIGE_DEVICE)
            {
                int packet_size = MV_CC_GetOptimalPacketSize(handle_);
                if (packet_size > 0)
                {
                    MV_CC_SetIntValueEx(handle_, "GevSCPSPacketSize", packet_size);
                }
            }

            /* ----------------固定关闭外触发并按三级优先级写入参数---------------- */
            MV_CC_SetEnumValue(handle_, "TriggerMode", 0);

            if (cfg.mfs_path.empty() == false)
            {
                int load_ret = MV_CC_FeatureLoad(handle_, cfg.mfs_path.c_str());
                if ((load_ret == MV_OK) == false)
                {
                    close_camera();
                    info_out = "MV_CC_FeatureLoad failed: " + cfg.mfs_path;
                    return false;
                }
            }
            else if (cfg.apply_camera_params)
            {
                MV_CC_SetEnumValue(handle_, "ExposureAuto", cfg.auto_exposure ? 2U : 0U);
                if (cfg.auto_exposure == false)
                {
                    MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(cfg.exposure_us));
                }

                MV_CC_SetEnumValue(handle_, "GainAuto", cfg.auto_gain ? 2U : 0U);
                if (cfg.auto_gain == false)
                {
                    MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(cfg.gain_db));
                }

                MV_CC_SetEnumValue(handle_, "BalanceWhiteAuto", cfg.auto_wb ? 2U : 0U);
                MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", cfg.fps_enable);
                if (cfg.fps_enable)
                {
                    MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(cfg.fps));
                }
            }

            /* ----------------设置 4 帧环形缓存并优先取最新帧降低延迟---------------- */
            MV_CC_SetImageNodeNum(handle_, cfg.image_node_num);
            MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly);

            if (MV_CC_StartGrabbing(handle_) == MV_OK)
            {
                is_grabbing_ = true;
                info_out = "Opened Hikvision camera SN=" + matched_sn;
                return true;
            }

            close_camera();
            info_out = "MV_CC_StartGrabbing failed for SN=" + matched_sn;
            return false;
        }

        /* ----------------阻塞获取一帧图像并统一转换为 OpenCV BGR8---------------- */
        bool grab_bgr(cv::Mat& out_bgr, uint32_t timeout_ms)
        {
            if (is_grabbing_ == false || handle_ == nullptr)
            {
                return false;
            }

            MV_FRAME_OUT frame{};
            if (MV_CC_GetImageBuffer(handle_, &frame, timeout_ms) == MV_OK)
            {
                uint32_t w = frame.stFrameInfo.nExtendWidth;
                uint32_t h = frame.stFrameInfo.nExtendHeight;
                if (w == 0) { w = frame.stFrameInfo.nWidth; }
                if (h == 0) { h = frame.stFrameInfo.nHeight; }

                bool ok = false;
                if (w > 0 && h > 0 && (frame.pBufAddr == nullptr) == false)
                {
                    out_bgr.create(static_cast<int>(h), static_cast<int>(w), CV_8UC3);
                    const uint32_t dst_bytes = w * h * 3U;

                    if (frame.stFrameInfo.enPixelType == PixelType_Gvsp_BGR8_Packed)
                    {
                        std::memcpy(out_bgr.data, frame.pBufAddr, dst_bytes);
                        ok = true;
                    }
                    else
                    {
                        MV_CC_PIXEL_CONVERT_PARAM_EX cvt{};
                        cvt.nWidth = w;
                        cvt.nHeight = h;
                        cvt.enSrcPixelType = frame.stFrameInfo.enPixelType;
                        cvt.pSrcData = frame.pBufAddr;
                        cvt.nSrcDataLen = frame.stFrameInfo.nFrameLen;
                        cvt.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
                        cvt.pDstBuffer = out_bgr.data;
                        cvt.nDstBufferSize = dst_bytes;
                        ok = (MV_CC_ConvertPixelTypeEx(handle_, &cvt) == MV_OK);
                    }
                }

                MV_CC_FreeImageBuffer(handle_, &frame);
                return ok;
            }

            return false;
        }

        /* ----------------查询设备在线状态---------------- */
        bool is_open() const
        {
            if (handle_ == nullptr)
            {
                return false;
            }
            return is_grabbing_;
        }

        bool is_connected() const
        {
            if (handle_ == nullptr)
            {
                return false;
            }
            return MV_CC_IsDeviceConnected(handle_);
        }

        /* ----------------安全停止取流、关闭设备并销毁句柄---------------- */
        void close_camera()
        {
            if (handle_ == nullptr)
            {
                return;
            }
            if (is_grabbing_)
            {
                MV_CC_StopGrabbing(handle_);
                is_grabbing_ = false;
            }
            if (is_open_)
            {
                MV_CC_CloseDevice(handle_);
                is_open_ = false;
            }
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
        }

    private:
        /* ----------------从设备信息结构体安全提取序列号字符串---------------- */
        static std::string extract_serial(const MV_CC_DEVICE_INFO* dev)
        {
            if (dev->nTLayerType == MV_USB_DEVICE)
            {
                const char* raw = reinterpret_cast<const char*>(dev->SpecialInfo.stUsb3VInfo.chSerialNumber);
                size_t len = strnlen(raw, sizeof(dev->SpecialInfo.stUsb3VInfo.chSerialNumber));
                return std::string(raw, len);
            }
            if (dev->nTLayerType == MV_GIGE_DEVICE)
            {
                const char* raw = reinterpret_cast<const char*>(dev->SpecialInfo.stGigEInfo.chSerialNumber);
                size_t len = strnlen(raw, sizeof(dev->SpecialInfo.stGigEInfo.chSerialNumber));
                return std::string(raw, len);
            }
            return "";
        }

        bool sdk_ready_ = false;
        bool is_open_ = false;
        bool is_grabbing_ = false;
        void* handle_ = nullptr;
    };
}
