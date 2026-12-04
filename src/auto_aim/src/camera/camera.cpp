#include "camera/camera.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "MvCameraControl.h"

namespace auto_aim {
    namespace {
        std::mutex sdk_mutex;
        unsigned int sdk_users = 0;

        void check(int result, const char *operation) {
            if (result == MV_OK) return;
            std::ostringstream message;
            message << operation << " failed (0x" << std::hex
                    << static_cast<unsigned int>(result) << ")";
            throw std::runtime_error(message.str());
        }

        void acquire_sdk() {
            std::lock_guard lock(sdk_mutex);
            if (sdk_users == 0) check(MV_CC_Initialize(), "MV_CC_Initialize");
            ++sdk_users;
        }

        void release_sdk() noexcept {
            std::lock_guard lock(sdk_mutex);
            if (--sdk_users == 0) MV_CC_Finalize();
        }

        template<std::size_t Size>
        std::string device_string(const unsigned char (&text)[Size]) {
            std::size_t length = 0;
            while (length < Size && text[length] != 0) ++length;
            return {reinterpret_cast<const char *>(text), length};
        }

        struct FrameBuffer {
            void *handle;
            MV_FRAME_OUT frame{};
            bool acquired = false;

            ~FrameBuffer() {
                if (acquired) MV_CC_FreeImageBuffer(handle, &frame);
            }
        };
    } // namespace

    Camera::Camera(CameraConfig config) : config_(std::move(config)) {
        if (config_.bayer_conversion_quality && *config_.bayer_conversion_quality > 3)
            throw std::invalid_argument("Bayer conversion quality must be between 0 and 3");
        if (!std::isfinite(config_.exposure_us) || config_.exposure_us <= 0 ||
            !std::isfinite(config_.gain) || config_.gain < 0 ||
            (config_.frame_rate &&
             (!std::isfinite(*config_.frame_rate) || *config_.frame_rate <= 0))) {
            throw std::invalid_argument("Invalid exposure, gain or frame rate");
        }
    }

    Camera::~Camera() {
        close();
    }

    void Camera::open() {
        close();
        acquire_sdk();
        sdk_acquired_ = true;
        try {
            MV_CC_DEVICE_INFO_LIST devices{};
            check(MV_CC_EnumDevices(MV_USB_DEVICE, &devices), "MV_CC_EnumDevices");

            MV_CC_DEVICE_INFO *selected = nullptr;
            for (unsigned int index = 0; index < devices.nDeviceNum; ++index) {
                auto *device = devices.pDeviceInfo[index];
                if (!device || device->nTLayerType != MV_USB_DEVICE) continue;
                if (!config_.serial_number.empty() &&
                    device_string(device->SpecialInfo.stUsb3VInfo.chSerialNumber) !=
                    config_.serial_number)
                    continue;
                if (selected) {
                    throw std::runtime_error("Multiple matching USB cameras, specify a unique serial number");
                }
                selected = device;
            }
            if (!selected) throw std::runtime_error("Requested USB camera was not found");

            check(MV_CC_CreateHandle(&handle_, selected), "MV_CC_CreateHandle");
            check(MV_CC_OpenDevice(handle_), "MV_CC_OpenDevice");
            opened_ = true;
            check(MV_CC_SetEnumValueByString(handle_, "AcquisitionMode", "Continuous"),
                  "Set AcquisitionMode");
            check(MV_CC_SetEnumValueByString(handle_, "TriggerMode", "Off"), "Set TriggerMode");
            check(MV_CC_SetEnumValueByString(handle_, "ExposureAuto", "Off"), "Set ExposureAuto");
            check(MV_CC_SetFloatValue(handle_, "ExposureTime", config_.exposure_us),
                  "Set ExposureTime");
            check(MV_CC_SetEnumValueByString(handle_, "GainAuto", "Off"), "Set GainAuto");
            check(MV_CC_SetFloatValue(handle_, "Gain", config_.gain), "Set Gain");
            if (config_.frame_rate) {
                check(MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true),
                      "Set AcquisitionFrameRateEnable");
                check(MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", *config_.frame_rate),
                      "Set AcquisitionFrameRate");
            }
            if (config_.bayer_conversion_quality) {
                check(MV_CC_SetBayerCvtQuality(handle_, *config_.bayer_conversion_quality),
                      "MV_CC_SetBayerCvtQuality");
            }
            check(MV_CC_SetImageNodeNum(handle_, 2), "MV_CC_SetImageNodeNum");
            check(MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly),
                  "MV_CC_SetGrabStrategy");
            check(MV_CC_StartGrabbing(handle_), "MV_CC_StartGrabbing");
            grabbing_ = true;
        } catch (...) {
            close();
            throw;
        }
    }

    void Camera::close() noexcept {
        if (handle_) {
            if (grabbing_) MV_CC_StopGrabbing(handle_);
            if (opened_) MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
        }
        handle_ = nullptr;
        opened_ = false;
        grabbing_ = false;
        if (sdk_acquired_) {
            release_sdk();
            sdk_acquired_ = false;
        }
    }

    bool Camera::is_connected() const {
        return opened_ && MV_CC_IsDeviceConnected(handle_);
    }

    std::optional<CameraFrame> Camera::read(std::chrono::milliseconds timeout) {
        return read_frame(nullptr, timeout);
    }

    std::optional<CameraFrame> Camera::read(
        std::vector<std::uint8_t> &storage, std::chrono::milliseconds timeout) {
        return read_frame(&storage, timeout);
    }

    std::optional<CameraFrame> Camera::read_frame(
        std::vector<std::uint8_t> *storage, std::chrono::milliseconds timeout) {
        if (!grabbing_) throw std::logic_error("Camera is not open");
        if (timeout.count() < 0 ||
            static_cast<std::uint64_t>(timeout.count()) > std::numeric_limits<unsigned int>::max()) {
            throw std::invalid_argument("Camera timeout is outside the SDK range");
        }

        FrameBuffer buffer{handle_};
        const int result = MV_CC_GetImageBuffer(handle_, &buffer.frame,
                                                static_cast<unsigned int>(timeout.count()));
        const auto received_at = std::chrono::steady_clock::now();
        if (static_cast<unsigned int>(result) == MV_E_NODATA) {
            if (!is_connected()) throw std::runtime_error("USB camera disconnected");
            return std::nullopt;
        }
        check(result, "MV_CC_GetImageBuffer");
        buffer.acquired = true;
        const auto &info = buffer.frame.stFrameInfo;
        const unsigned int width = info.nWidth;
        const unsigned int height = info.nHeight;
        const std::uint64_t bytes = static_cast<std::uint64_t>(width) * height * 3;
        if (!buffer.frame.pBufAddr || width == 0 || height == 0 ||
            bytes > std::numeric_limits<unsigned int>::max()) {
            throw std::runtime_error("Invalid camera frame dimensions or buffer");
        }

        CameraFrame output;
        if (storage) {
            storage->resize(static_cast<std::size_t>(bytes));
            output.image = cv::Mat(static_cast<int>(height), static_cast<int>(width),
                                   CV_8UC3, storage->data());
        } else {
            output.image.create(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
        }
        output.received_at = received_at;
        output.device_timestamp =
                (static_cast<std::uint64_t>(info.nDevTimeStampHigh) << 32) | info.nDevTimeStampLow;
        output.sequence = info.nFrameNum;

        MV_CC_PIXEL_CONVERT_PARAM_EX conversion{};
        conversion.nWidth = width;
        conversion.nHeight = height;
        conversion.enSrcPixelType = info.enPixelType;
        conversion.pSrcData = buffer.frame.pBufAddr;
        conversion.nSrcDataLen = info.nFrameLen;
        conversion.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
        conversion.pDstBuffer = output.image.data;
        conversion.nDstBufferSize = static_cast<unsigned int>(bytes);
        check(MV_CC_ConvertPixelTypeEx(handle_, &conversion), "MV_CC_ConvertPixelTypeEx");
        if (conversion.nDstLen != bytes) throw std::runtime_error("Incomplete converted camera frame");

        const int release_result = MV_CC_FreeImageBuffer(handle_, &buffer.frame);
        buffer.acquired = false;
        check(release_result, "MV_CC_FreeImageBuffer");
        return output;
    }
} // namespace auto_aim
