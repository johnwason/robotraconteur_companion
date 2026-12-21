/**
 * @file ImageUtil.h
 *
 * @author John Wason, PhD
 *
 * @copyright Copyright 2024 Wason Technology, LLC
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * @par
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "com__robotraconteur__image.h"

#include <opencv2/core/version.hpp>

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 3
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#else
#include <opencv2/opencv.hpp>
#endif

#pragma once

#include <boost/predef/other/endian.h>

#include <cctype>
#include <limits>
#include <string>
#include <vector>

#if !defined(BOOST_ENDIAN_LITTLE_BYTE_AVAILABLE)
BOOST_STATIC_ASSERT(false);
#endif

namespace RobotRaconteur
{
namespace Companion
{
namespace Util
{

/**
 * @brief Get the OpenCV Mat type used for a Robot Raconteur raw image encoding
 *
 * Mapping of Robot Raconteur encodings to OpenCV Mat types:
 * - rgb888, bgr888: CV_8UC3 (rgb888 is stored as BGR in the Mat)
 * - rgba8888, bgra8888: CV_8UC4 (rgba8888 is stored as BGRA in the Mat)
 * - rgba16_16_16_16, bgra16_16_16_16: CV_16UC4 (rgba16_16_16_16 is stored as BGRA in the Mat)
 * - mono8: CV_8UC1
 * - bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, bayer_grbg8888: CV_8UC1 (raw sensor data, see BayerToBGR())
 * - mono16, depth_u16: CV_16UC1
 * - depth_i16: CV_16SC1
 * - mono32, depth_u32, depth_i32: CV_32SC1
 * - mono_f16: CV_16FC1 (OpenCV 4 or newer)
 * - mono_f32, depth_f32: CV_32FC1
 * - mono_f64, depth_f64: CV_64FC1
 *
 * depth_u64 and depth_i64 are not supported because OpenCV Mat has no 64-bit integer type.
 * compressed images must use the CompressedImage functions.
 *
 * @param encoding The Robot Raconteur image encoding
 * @return int The OpenCV Mat type
 * @throws InvalidArgumentException if the encoding is not supported
 */
static int ImageEncodingToMatType(com::robotraconteur::image::ImageEncoding::ImageEncoding encoding)
{
    namespace enc = com::robotraconteur::image::ImageEncoding;
    switch (encoding)
    {
    case enc::rgb888:
    case enc::bgr888:
        return CV_8UC3;
    case enc::rgba8888:
    case enc::bgra8888:
        return CV_8UC4;
    case enc::rgba16_16_16_16:
    case enc::bgra16_16_16_16:
        return CV_16UC4;
    case enc::mono8:
    case enc::bayer_rggb8888:
    case enc::bayer_bggr8888:
    case enc::bayer_gbrg8888:
    case enc::bayer_grbg8888:
        return CV_8UC1;
    case enc::mono16:
    case enc::depth_u16:
        return CV_16UC1;
    case enc::depth_i16:
        return CV_16SC1;
    case enc::mono32:
    case enc::depth_u32:
    case enc::depth_i32:
        return CV_32SC1;
#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 4
    case enc::mono_f16:
        return CV_16FC1;
#endif
    case enc::mono_f32:
    case enc::depth_f32:
        return CV_32FC1;
    case enc::mono_f64:
    case enc::depth_f64:
        return CV_64FC1;
    case enc::depth_u64:
    case enc::depth_i64:
        throw InvalidArgumentException("64-bit integer image encodings are not supported by OpenCV Mat");
    case enc::compressed:
        throw InvalidArgumentException("Compressed images must use the CompressedImage conversion functions");
    default:
        throw InvalidArgumentException("Unsupported image encoding");
    }
}

/**
 * @brief Get the default Robot Raconteur image encoding for an OpenCV Mat type
 *
 * Mapping of OpenCV Mat types to Robot Raconteur encodings:
 * - CV_8UC1: mono8
 * - CV_8UC3: bgr888
 * - CV_8UC4: bgra8888
 * - CV_16UC1: mono16
 * - CV_16UC4: bgra16_16_16_16
 * - CV_16SC1: depth_i16
 * - CV_32SC1: depth_i32
 * - CV_16FC1: mono_f16 (OpenCV 4 or newer)
 * - CV_32FC1: mono_f32
 * - CV_64FC1: mono_f64
 *
 * @param mat_type The OpenCV Mat type, for example from cv::Mat::type()
 * @return com::robotraconteur::image::ImageEncoding::ImageEncoding The image encoding
 * @throws InvalidArgumentException if there is no matching encoding
 */
static com::robotraconteur::image::ImageEncoding::ImageEncoding MatTypeToImageEncoding(int mat_type)
{
    namespace enc = com::robotraconteur::image::ImageEncoding;
    switch (mat_type)
    {
    case CV_8UC1:
        return enc::mono8;
    case CV_8UC3:
        return enc::bgr888;
    case CV_8UC4:
        return enc::bgra8888;
    case CV_16UC1:
        return enc::mono16;
    case CV_16UC4:
        return enc::bgra16_16_16_16;
    case CV_16SC1:
        return enc::depth_i16;
    case CV_32SC1:
        return enc::depth_i32;
#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 4
    case CV_16FC1:
        return enc::mono_f16;
#endif
    case CV_32FC1:
        return enc::mono_f32;
    case CV_64FC1:
        return enc::mono_f64;
    default:
        throw InvalidArgumentException("No Robot Raconteur image encoding for OpenCV Mat type");
    }
}

namespace ImageUtilDetail
{
// cvtColor code to swap between the RR channel order and the OpenCV BGR(A) channel order, or -1 if none needed.
// The swap is symmetric, so the same code converts in both directions.
static int RGBSwapCode(com::robotraconteur::image::ImageEncoding::ImageEncoding encoding)
{
    namespace enc = com::robotraconteur::image::ImageEncoding;
    switch (encoding)
    {
    case enc::rgb888:
        return cv::COLOR_RGB2BGR;
    case enc::rgba8888:
    case enc::rgba16_16_16_16:
        return cv::COLOR_RGBA2BGRA;
    default:
        return -1;
    }
}
} // namespace ImageUtilDetail

/**
 * @brief Convert a Robot Raconteur standard image to an OpenCV Mat without copying the data
 *
 * Returns a Mat that points directly at the data of the Robot Raconteur image when possible. The
 * returned Mat does not own the data: the image must stay alive and unmodified while the Mat is used.
 * The image step (row padding) is honored.
 *
 * Encodings that need a channel swap (rgb888, rgba8888, rgba16_16_16_16) return a converted copy
 * in BGR(A) order. The input image is never modified.
 *
 * See ImageEncodingToMatType() for the supported encodings.
 *
 * @param image The com.robotraconteur.image.Image to convert
 * @return cv::Mat The OpenCV Mat
 */
static cv::Mat ImageToMatShallow(const com::robotraconteur::image::ImagePtr& image)
{
    if (!image)
    {
        throw InvalidArgumentException("Image is null");
    }

    if (!image->image_info)
    {
        throw InvalidArgumentException("ImageInfo is null");
    }

    if (!image->data || image->data->size() == 0)
    {
        throw InvalidArgumentException("Image data is empty");
    }

    size_t width = image->image_info->width;
    size_t height = image->image_info->height;
    size_t step = image->image_info->step;

    if (width == 0 || height == 0)
    {
        throw InvalidArgumentException("Invalid image dimensions");
    }

    int mat_type = ImageEncodingToMatType(image->image_info->encoding);

    size_t elem_size = CV_ELEM_SIZE(mat_type);
    size_t elem_size1 = CV_ELEM_SIZE1(mat_type);

    if (width > std::numeric_limits<size_t>::max() / elem_size)
    {
        throw InvalidArgumentException("Invalid image dimensions");
    }

    size_t packed_step = width * elem_size;
    if (step == 0)
    {
        step = packed_step;
    }

    if (step < packed_step)
    {
        throw InvalidArgumentException("Image step is smaller than the image row size");
    }

    if (step % elem_size1 != 0)
    {
        throw InvalidArgumentException("Image step is not a multiple of the pixel element size");
    }

    if (step > std::numeric_limits<size_t>::max() / height)
    {
        throw InvalidArgumentException("Invalid image dimensions");
    }

    size_t expected_bytes = step * height;
    if (expected_bytes != image->data->size())
    {
        throw InvalidArgumentException("Image data size does not match expected size");
    }

    cv::Mat mat(boost::numeric_cast<int>(height), boost::numeric_cast<int>(width), mat_type, image->data->data(), step);

    int swap_code = ImageUtilDetail::RGBSwapCode(image->image_info->encoding);
    if (swap_code >= 0)
    {
        cv::Mat swapped;
        cv::cvtColor(mat, swapped, swap_code);
        return swapped;
    }

    return mat;
}

/**
 * @brief Convert a Robot Raconteur standard image to an OpenCV Mat
 *
 * Converts a com.robotraconteur.image.Image to an OpenCV Mat. The returned Mat owns a copy of the data.
 * The image step (row padding) is honored, and the returned Mat is continuous.
 *
 * Currently supported Robot Raconteur encodings:
 * - rgb888 (converted to BGR)
 * - rgba8888 (converted to BGRA)
 * - bgr888
 * - bgra8888
 * - rgba16_16_16_16 (converted to BGRA)
 * - bgra16_16_16_16
 * - mono8
 * - bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, bayer_grbg8888 (raw single channel, see BayerToBGR())
 * - mono16, depth_u16
 * - depth_i16
 * - mono32, depth_u32, depth_i32
 * - mono_f16 (OpenCV 4 or newer)
 * - mono_f32, depth_f32
 * - mono_f64, depth_f64
 *
 * @param image The com.robotraconteur.imaging.Image to convert
 * @return cv::Mat The OpenCV Mat
 */
static cv::Mat ImageToMat(const com::robotraconteur::image::ImagePtr& image)
{
    cv::Mat mat = ImageToMatShallow(image);
    if (mat.data == image->data->data())
    {
        return mat.clone();
    }
    return mat;
}

/**
 * @brief Convert an OpenCV Mat to a Robot Raconteur standard image
 *
 * Converts an OpenCV Mat to a com.robotraconteur.image.Image
 *
 * Currently supported Robot Raconteur encodings:
 * - rgb888 (Mat must be BGR)
 * - rgba8888 (Mat must be BGRA)
 * - bgr888
 * - bgra8888
 * - rgba16_16_16_16 (Mat must be BGRA)
 * - bgra16_16_16_16
 * - mono8
 * - bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, bayer_grbg8888 (raw single channel)
 * - mono16, depth_u16
 * - depth_i16
 * - mono32, depth_u32, depth_i32
 * - mono_f16 (OpenCV 4 or newer)
 * - mono_f32, depth_f32
 * - mono_f64, depth_f64
 *
 * The type of the input Mat must match the specified encoding. See ImageEncodingToMatType().
 * The output data is always packed (no row padding).
 *
 * @param mat The OpenCV Mat to convert
 * @param encoding The desired Robot Raconteur image encoding
 * @return com::robotraconteur::image::ImagePtr The Robot Raconteur image
 */

static com::robotraconteur::image::ImagePtr MatToImage(
    const cv::Mat& mat, com::robotraconteur::image::ImageEncoding::ImageEncoding encoding)
{
    if (mat.empty())
    {
        throw InvalidArgumentException("Mat is empty");
    }

    int mat_type = ImageEncodingToMatType(encoding);

    if (mat.type() != mat_type)
    {
        throw InvalidArgumentException("Invalid image type passed for specified encoding");
    }

    com::robotraconteur::image::ImagePtr image(new com::robotraconteur::image::Image());
    com::robotraconteur::image::ImageInfoPtr image_info(new com::robotraconteur::image::ImageInfo());
    image->image_info = image_info;

    image_info->width = mat.cols;
    image_info->height = mat.rows;
    // The output data is always packed (no row padding), even if the input Mat is not continuous
    size_t packed_step = (size_t)mat.cols * mat.elemSize();
    image_info->step = boost::numeric_cast<uint32_t>(packed_step);
    image_info->encoding = encoding;

    RobotRaconteur::RRArrayPtr<uint8_t> rr_data =
        RobotRaconteur::AllocateRRArray<uint8_t>(mat.total() * mat.elemSize());
    cv::Mat rr_mat_target(mat.rows, mat.cols, mat_type, rr_data->data(), packed_step);
    int swap_code = ImageUtilDetail::RGBSwapCode(encoding);
    if (swap_code >= 0)
    {
        cv::cvtColor(mat, rr_mat_target, swap_code);
    }
    else
    {
        mat.copyTo(rr_mat_target);
    }
    image->data = rr_data;

    return image;
}

/**
 * @brief Debayer a raw Bayer pattern Mat to BGR
 *
 * Converts a CV_8UC1 Mat containing raw Bayer sensor data, for example from ImageToMat() with one of the
 * bayer_* encodings, to a CV_8UC3 BGR Mat using cv::cvtColor.
 *
 * @param mat The raw CV_8UC1 Bayer Mat
 * @param encoding The Bayer pattern: bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, or bayer_grbg8888
 * @return cv::Mat The debayered BGR Mat
 */
static cv::Mat BayerToBGR(const cv::Mat& mat, com::robotraconteur::image::ImageEncoding::ImageEncoding encoding)
{
    namespace enc = com::robotraconteur::image::ImageEncoding;
    if (mat.empty())
    {
        throw InvalidArgumentException("Mat is empty");
    }
    if (mat.type() != CV_8UC1)
    {
        throw InvalidArgumentException("Bayer Mat must be CV_8UC1");
    }

    // OpenCV names Bayer conversions by the second row of the pattern, so an RGGB sensor uses COLOR_BayerBG2BGR
    int code = -1;
    switch (encoding)
    {
    case enc::bayer_rggb8888:
        code = cv::COLOR_BayerBG2BGR;
        break;
    case enc::bayer_bggr8888:
        code = cv::COLOR_BayerRG2BGR;
        break;
    case enc::bayer_gbrg8888:
        code = cv::COLOR_BayerGR2BGR;
        break;
    case enc::bayer_grbg8888:
        code = cv::COLOR_BayerGB2BGR;
        break;
    default:
        throw InvalidArgumentException("Encoding is not a Bayer pattern");
    }

    cv::Mat bgr;
    cv::cvtColor(mat, bgr, code);
    return bgr;
}

namespace ImageUtilDetail
{
template <typename T>
static bool MatchMagic(const T& data, size_t len, size_t offset, const std::string& magic)
{
    if (len < offset + magic.size())
    {
        return false;
    }
    for (size_t i = 0; i < magic.size(); i++)
    {
        if (data[offset + i] != static_cast<uint8_t>(magic[i]))
        {
            return false;
        }
    }
    return true;
}

template <typename T>
static std::string DetectCompressedImageFormatImpl(const T& data, size_t len)
{
    if (MatchMagic(data, len, 0, std::string("\xFF\xD8\xFF", 3)))
    {
        return ".jpg";
    }
    if (MatchMagic(data, len, 0, std::string("\x89PNG\r\n\x1A\n", 8)))
    {
        return ".png";
    }
    if (MatchMagic(data, len, 0, std::string("II*\0", 4)) || MatchMagic(data, len, 0, std::string("MM\0*", 4)))
    {
        return ".tiff";
    }
    if (MatchMagic(data, len, 0, std::string("RIFF", 4)) && MatchMagic(data, len, 8, std::string("WEBP", 4)))
    {
        return ".webp";
    }
    if (MatchMagic(data, len, 0, std::string("\0\0\0\x0CjP  \r\n\x87\n", 12)) ||
        MatchMagic(data, len, 0, std::string("\xFF\x4F\xFF\x51", 4)))
    {
        return ".jp2";
    }
    if (MatchMagic(data, len, 0, std::string("v/1\x01", 4)))
    {
        return ".exr";
    }
    if (MatchMagic(data, len, 0, std::string("PF", 2)) || MatchMagic(data, len, 0, std::string("Pf", 2)))
    {
        return ".pfm";
    }
    if (MatchMagic(data, len, 0, std::string("P5", 2)) || MatchMagic(data, len, 0, std::string("P2", 2)))
    {
        return ".pgm";
    }
    if (MatchMagic(data, len, 0, std::string("P6", 2)) || MatchMagic(data, len, 0, std::string("P3", 2)))
    {
        return ".ppm";
    }
    // BMP magic is short, so also require the reserved header fields to be zero
    if (MatchMagic(data, len, 0, std::string("BM", 2)) && MatchMagic(data, len, 6, std::string("\0\0\0\0", 4)))
    {
        return ".bmp";
    }
    return "";
}
} // namespace ImageUtilDetail

/**
 * @brief Detect the format of compressed image data from its magic bytes
 *
 * The com.robotraconteur.image.CompressedImage structure does not store the format. Use the magic bytes
 * at the start of the data to determine it. Does not require OpenCV codec support.
 *
 * @param data The compressed image data
 * @return std::string The file extension of the format: ".jpg", ".png", ".tiff", ".webp", ".jp2", ".exr",
 *  ".pfm", ".pgm", ".ppm", or ".bmp". An empty string is returned if the format is not recognized.
 */
static std::string DetectCompressedImageFormat(const RobotRaconteur::RRArrayPtr<uint8_t>& data)
{
    if (!data)
    {
        return "";
    }
    return ImageUtilDetail::DetectCompressedImageFormatImpl(*data, data->size());
}

/**
 * @brief Detect the format of compressed image data from its magic bytes
 *
 * @param data The compressed image data
 * @return std::string The file extension of the format, or an empty string if not recognized. See
 *  DetectCompressedImageFormat(const RobotRaconteur::RRArrayPtr<uint8_t>&)
 */
static std::string DetectCompressedImageFormat(const std::vector<uint8_t>& data)
{
    return ImageUtilDetail::DetectCompressedImageFormatImpl(data, data.size());
}

/**
 * @brief Detect the format of a Robot Raconteur compressed image from its magic bytes
 *
 * @param image The compressed image
 * @return std::string The file extension of the format, or an empty string if not recognized. See
 *  DetectCompressedImageFormat(const RobotRaconteur::RRArrayPtr<uint8_t>&)
 */
static std::string DetectCompressedImageFormat(const com::robotraconteur::image::CompressedImagePtr& image)
{
    if (!image)
    {
        throw InvalidArgumentException("CompressedImage is null");
    }
    return DetectCompressedImageFormat(image->data);
}

/**
 * @brief Create a Robot Raconteur compressed image from data that is already encoded
 *
 * Wraps already encoded image data, such as MJPEG frames from a camera or the contents of an image file,
 * in a com.robotraconteur.image.CompressedImage without decoding or encoding it.
 *
 * @param data The encoded image data
 * @param width The width of the image in pixels
 * @param height The height of the image in pixels
 * @return com::robotraconteur::image::CompressedImagePtr The Robot Raconteur compressed image
 */
static com::robotraconteur::image::CompressedImagePtr CreateCompressedImage(
    const RobotRaconteur::RRArrayPtr<uint8_t>& data, uint32_t width, uint32_t height)
{
    if (!data || data->size() == 0)
    {
        throw InvalidArgumentException("CompressedImage data is empty");
    }

    if (width == 0 || height == 0)
    {
        throw InvalidArgumentException("Invalid image dimensions");
    }

    com::robotraconteur::image::CompressedImagePtr image(new com::robotraconteur::image::CompressedImage());
    com::robotraconteur::image::ImageInfoPtr image_info(new com::robotraconteur::image::ImageInfo());
    image->image_info = image_info;

    image_info->width = width;
    image_info->height = height;
    image_info->step = 0;
    image_info->encoding = com::robotraconteur::image::ImageEncoding::compressed;

    image->data = data;

    return image;
}

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 3

namespace ImageUtilDetail
{
// Normalize a file extension or file name such as "*.JPEG" to a canonical extension such as ".jpg"
static std::string NormalizeCompressedImageExtension(const std::string& ext)
{
    std::string e = ext;
    size_t dot = e.rfind('.');
    if (dot != std::string::npos)
    {
        e = e.substr(dot + 1);
    }
    for (size_t i = 0; i < e.size(); i++)
    {
        e[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(e[i])));
    }
    if (e.empty())
    {
        return "";
    }
    if (e == "jpeg" || e == "jpe")
    {
        return ".jpg";
    }
    if (e == "tif")
    {
        return ".tiff";
    }
    if (e == "dib")
    {
        return ".bmp";
    }
    if (e == "j2k")
    {
        return ".jp2";
    }
    return "." + e;
}
} // namespace ImageUtilDetail

/**
 * @brief Check if a compressed image format can store an OpenCV Mat type without corrupting it
 *
 * cv::imencode silently converts data it cannot store, for example saturating 16-bit or floating point
 * data to 8 bits for JPEG. This function checks that a format can store a Mat type as is.
 *
 * Supported formats and Mat types:
 * - .jpg: CV_8U with 1 or 3 channels (lossy)
 * - .png: CV_8U or CV_16U with 1, 3, or 4 channels
 * - .webp: CV_8U with 3 or 4 channels
 * - .bmp: CV_8U with 1 or 3 channels
 * - .tiff: CV_8U or CV_16U with 1, 3, or 4 channels, or CV_32F, CV_64F (OpenCV 4 or newer), or CV_16S and
 *   CV_32S (OpenCV 4.6 or newer) with 1 channel
 * - .jp2: CV_8U or CV_16U with 1 or 3 channels
 * - .pgm: CV_8U or CV_16U with 1 channel
 * - .ppm: CV_8U or CV_16U with 3 channels
 * - .pfm: CV_32F with 1 or 3 channels
 * - .exr: CV_32F with 1, 3, or 4 channels
 *
 * Other formats are not supported. This function does not check if the OpenCV build includes the encoder.
 *
 * @param ext The file extension for the format (e.g., ".jpg", ".png")
 * @param mat_type The OpenCV Mat type, for example from cv::Mat::type()
 * @return true The format can store the Mat type
 * @return false The format cannot store the Mat type, or the format is not supported
 */
static bool IsCompressedImageFormatSupported(const std::string& ext, int mat_type)
{
    std::string e = ImageUtilDetail::NormalizeCompressedImageExtension(ext);
    int depth = CV_MAT_DEPTH(mat_type);
    int ch = CV_MAT_CN(mat_type);
    bool u8 = depth == CV_8U;
    bool u8_u16 = depth == CV_8U || depth == CV_16U;

    if (e == ".jpg")
    {
        return u8 && (ch == 1 || ch == 3);
    }
    if (e == ".png")
    {
        return u8_u16 && (ch == 1 || ch == 3 || ch == 4);
    }
    if (e == ".webp")
    {
        return u8 && (ch == 3 || ch == 4);
    }
    if (e == ".bmp")
    {
        return u8 && (ch == 1 || ch == 3);
    }
    if (e == ".tiff")
    {
        if (u8_u16 && (ch == 1 || ch == 3 || ch == 4))
        {
            return true;
        }
        if (ch != 1)
        {
            return false;
        }
        if (depth == CV_32F)
        {
            return true;
        }
        // Older OpenCV TIFF encoders convert these depths to 8 bits
#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 4
        if (depth == CV_64F)
        {
            return true;
        }
#endif
#if !defined(CV_VERSION_EPOCH) && (CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 6))
        if (depth == CV_16S || depth == CV_32S)
        {
            return true;
        }
#endif
        return false;
    }
    if (e == ".jp2")
    {
        return u8_u16 && (ch == 1 || ch == 3);
    }
    if (e == ".pgm")
    {
        return u8_u16 && ch == 1;
    }
    if (e == ".ppm")
    {
        return u8_u16 && ch == 3;
    }
    if (e == ".pfm")
    {
        return depth == CV_32F && (ch == 1 || ch == 3);
    }
    if (e == ".exr")
    {
        return depth == CV_32F && (ch == 1 || ch == 3 || ch == 4);
    }
    return false;
}

/**
 * @brief Check if a compressed image format can store an OpenCV Mat without corrupting it
 *
 * See IsCompressedImageFormatSupported(const std::string&, int)
 *
 * @param ext The file extension for the format (e.g., ".jpg", ".png")
 * @param mat The OpenCV Mat
 * @return true The format can store the Mat
 * @return false The format cannot store the Mat, or the format is not supported
 */
static bool IsCompressedImageFormatSupported(const std::string& ext, const cv::Mat& mat)
{
    return IsCompressedImageFormatSupported(ext, mat.type());
}

/**
 * @brief Get a lossless compressed image format for an OpenCV Mat
 *
 * Returns ".png" for CV_8U and CV_16U Mats with 1, 3, or 4 channels, and ".tiff" for single
 * channel CV_16S, CV_32S, CV_32F, and CV_64F Mats. Older OpenCV versions cannot store some of these
 * types losslessly, see IsCompressedImageFormatSupported().
 *
 * @param mat The OpenCV Mat
 * @return std::string The file extension of the lossless format
 * @throws InvalidArgumentException if there is no lossless format for the Mat type
 */
static std::string GetLosslessCompressedImageFormat(const cv::Mat& mat)
{
    if (IsCompressedImageFormatSupported(".png", mat))
    {
        return ".png";
    }
    if (IsCompressedImageFormatSupported(".tiff", mat))
    {
        return ".tiff";
    }
    throw InvalidArgumentException("No lossless compressed image format available for Mat type");
}

/**
 * @brief Convert an OpenCV Mat to a Robot Raconteur compressed image
 *
 * Converts an OpenCV Mat to a com.robotraconteur.image.CompressedImage
 *
 * Uses cv::imencode to compress the image. The format must be able to store the Mat type,
 * see IsCompressedImageFormatSupported(). For example, a CV_16UC1 Mat cannot be stored as JPEG.
 * Use MatToCompressedImageLossless() to select a format automatically, or MatToDisplayMat() to
 * convert high bit depth images to 8 bits for display.
 *
 * @param ext The file extension for the desired encoding (e.g., ".jpg", ".png")
 * @param mat The OpenCV Mat to convert
 * @param params Optional parameters for cv::imencode
 * @return com::robotraconteur::image::CompressedImagePtr The Robot Raconteur compressed image
 * @throws InvalidArgumentException if the Mat is empty, the format cannot store the Mat type, or encoding fails
 */
static com::robotraconteur::image::CompressedImagePtr MatToCompressedImage(
    const std::string& ext, const cv::Mat& mat, const std::vector<int>& params = std::vector<int>())
{
    if (mat.empty())
    {
        throw InvalidArgumentException("Mat is empty");
    }

    if (!IsCompressedImageFormatSupported(ext, mat))
    {
        throw InvalidArgumentException("Compressed image format \"" + ext +
                                       "\" is not supported or cannot store the Mat type");
    }

    std::vector<uchar> encoded_buffer;
    bool success = cv::imencode(ImageUtilDetail::NormalizeCompressedImageExtension(ext), mat, encoded_buffer, params);
    if (!success || encoded_buffer.empty())
    {
        throw InvalidArgumentException("Failed to encode image to compressed format");
    }

    com::robotraconteur::image::CompressedImagePtr image(new com::robotraconteur::image::CompressedImage());
    com::robotraconteur::image::ImageInfoPtr image_info(new com::robotraconteur::image::ImageInfo());
    image->image_info = image_info;

    image_info->width = mat.cols;
    image_info->height = mat.rows;
    image_info->step = 0;
    image_info->encoding = com::robotraconteur::image::ImageEncoding::compressed;

    image->data = RobotRaconteur::AttachRRArrayCopy<uint8_t>((uint8_t*)&encoded_buffer[0], encoded_buffer.size());

    return image;
}

/**
 * @brief Convert an OpenCV Mat to a Robot Raconteur compressed image using a lossless format
 *
 * The format is selected using GetLosslessCompressedImageFormat()
 *
 * @param mat The OpenCV Mat to convert
 * @return com::robotraconteur::image::CompressedImagePtr The Robot Raconteur compressed image
 */
static com::robotraconteur::image::CompressedImagePtr MatToCompressedImageLossless(const cv::Mat& mat)
{
    if (mat.empty())
    {
        throw InvalidArgumentException("Mat is empty");
    }
    return MatToCompressedImage(GetLosslessCompressedImageFormat(mat), mat);
}

/**
 * @brief Convert a Robot Raconteur compressed image to an OpenCV Mat
 *
 * Converts a com.robotraconteur.image.CompressedImage to an OpenCV Mat
 *
 * The encoding must be supported by cv::imdecode
 *
 * Uses cv::imdecode to decompress the image. Unless one of the cv::IMREAD_REDUCED_* flags is used,
 * the decoded image dimensions must match the ImageInfo.
 *
 * @param image The com.robotraconteur.image.CompressedImage to convert
 * @param flags The cv::imdecode flags
 * @return cv::Mat The OpenCV Mat
 */
static cv::Mat CompressedImageToMat(const com::robotraconteur::image::CompressedImagePtr& image, int flags)
{
    if (!image)
    {
        throw InvalidArgumentException("CompressedImage is null");
    }

    if (!image->image_info)
    {
        throw InvalidArgumentException("ImageInfo is null");
    }

    if (!image->data || image->data->size() == 0)
    {
        throw InvalidArgumentException("CompressedImage data is empty");
    }

    // Create mat from the encoded data
    cv::Mat encoded_buffer(1, boost::numeric_cast<int>(image->data->size()), CV_8UC1, (void*)image->data->data());
    cv::Mat mat = cv::imdecode(encoded_buffer, flags);
    if (mat.empty())
    {
        throw InvalidArgumentException("Failed to decode CompressedImage data");
    }

    // IMREAD_REDUCED_* flags (16, 32, 64) scale the decoded image. Use the values directly because older
    // OpenCV 3 releases do not define the names.
    bool reduced = flags >= 0 && (flags & (16 | 32 | 64)) != 0;
    if (!reduced && ((uint32_t)mat.cols != image->image_info->width || (uint32_t)mat.rows != image->image_info->height))
    {
        throw InvalidArgumentException("Decoded image dimensions do not match ImageInfo");
    }

    return mat;
}

/**
 * @brief Convert a Robot Raconteur compressed image to an OpenCV Mat
 *
 * Converts a com.robotraconteur.image.CompressedImage to an OpenCV Mat
 *
 * The encoding must be supported by cv::imdecode
 *
 * Uses cv::imdecode with cv::IMREAD_UNCHANGED to decompress the image
 *
 * @param image The com.robotraconteur.image.CompressedImage to convert
 * @return cv::Mat The OpenCV Mat
 */
static cv::Mat CompressedImageToMat(const com::robotraconteur::image::CompressedImagePtr& image)
{
    return CompressedImageToMat(image, cv::IMREAD_UNCHANGED);
}

/**
 * @brief Convert a Robot Raconteur raw image to a Robot Raconteur compressed image
 *
 * The image is converted using ImageToMatShallow() and MatToCompressedImage(). The data_header is copied.
 *
 * @param image The com.robotraconteur.image.Image to compress
 * @param ext The file extension for the desired encoding (e.g., ".jpg", ".png")
 * @param params Optional parameters for cv::imencode
 * @return com::robotraconteur::image::CompressedImagePtr The Robot Raconteur compressed image
 */
static com::robotraconteur::image::CompressedImagePtr ImageToCompressedImage(
    const com::robotraconteur::image::ImagePtr& image, const std::string& ext,
    const std::vector<int>& params = std::vector<int>())
{
    cv::Mat mat = ImageToMatShallow(image);
    com::robotraconteur::image::CompressedImagePtr ret = MatToCompressedImage(ext, mat, params);
    ret->image_info->data_header = image->image_info->data_header;
    return ret;
}

/**
 * @brief Convert a Robot Raconteur raw image to a Robot Raconteur compressed image using a lossless format
 *
 * The format is selected using GetLosslessCompressedImageFormat(). Color images use PNG, 8 and 16-bit
 * monochrome images use PNG, and signed integer and floating point images use TIFF. The data_header is copied.
 *
 * @param image The com.robotraconteur.image.Image to compress
 * @return com::robotraconteur::image::CompressedImagePtr The Robot Raconteur compressed image
 */
static com::robotraconteur::image::CompressedImagePtr ImageToCompressedImageLossless(
    const com::robotraconteur::image::ImagePtr& image)
{
    cv::Mat mat = ImageToMatShallow(image);
    com::robotraconteur::image::CompressedImagePtr ret = MatToCompressedImageLossless(mat);
    ret->image_info->data_header = image->image_info->data_header;
    return ret;
}

/**
 * @brief Convert a Robot Raconteur compressed image to a Robot Raconteur raw image
 *
 * The image is decoded using CompressedImageToMat(), and the encoding is selected using
 * MatTypeToImageEncoding(). Color images are returned as bgr888 or bgra8888. The data_header is copied.
 *
 * @param image The com.robotraconteur.image.CompressedImage to decompress
 * @param flags The cv::imdecode flags
 * @return com::robotraconteur::image::ImagePtr The Robot Raconteur raw image
 */
static com::robotraconteur::image::ImagePtr CompressedImageToImage(
    const com::robotraconteur::image::CompressedImagePtr& image, int flags = cv::IMREAD_UNCHANGED)
{
    cv::Mat mat = CompressedImageToMat(image, flags);
    com::robotraconteur::image::ImagePtr ret = MatToImage(mat, MatTypeToImageEncoding(mat.type()));
    ret->image_info->data_header = image->image_info->data_header;
    return ret;
}

/**
 * @brief Convert an OpenCV Mat to an 8-bit Mat for display
 *
 * Linearly scales the Mat so that min_val maps to 0 and max_val maps to 255, and converts it to CV_8U.
 * Values outside the range are clamped. Non-finite values (NaN and infinity) map to 0. This is useful to
 * display or JPEG compress high bit depth images, such as thermal or depth images.
 *
 * If min_val equals max_val, the range is taken from the minimum and maximum finite values in the Mat,
 * except that CV_8U Mats are returned unchanged.
 *
 * If colormap is not negative, cv::applyColorMap is used to convert the result to a BGR image. The colormap
 * is one of the cv::ColormapTypes, for example cv::COLORMAP_JET. A colormap can only be applied to a single
 * channel Mat.
 *
 * @param mat The OpenCV Mat to convert
 * @param min_val The value that maps to 0
 * @param max_val The value that maps to 255
 * @param colormap The cv::ColormapTypes colormap, or -1 for none
 * @return cv::Mat The 8-bit Mat
 */
static cv::Mat MatToDisplayMat(const cv::Mat& mat, double min_val, double max_val, int colormap = -1)
{
    if (mat.empty())
    {
        throw InvalidArgumentException("Mat is empty");
    }

    if (min_val > max_val)
    {
        throw InvalidArgumentException("min_val must not be greater than max_val");
    }

    if (colormap >= 0 && mat.channels() != 1)
    {
        throw InvalidArgumentException("Colormap can only be applied to a single channel Mat");
    }

    bool auto_range = (min_val == max_val);

    cv::Mat out;
    if (mat.depth() == CV_8U && auto_range)
    {
        out = mat.clone();
    }
    else
    {
        cv::Mat d;
        mat.convertTo(d, CV_64F);
        // Treat all channels as one, so the same range is used for all channels
        cv::Mat d1 = d.reshape(1);
        cv::Mat d1_abs = cv::abs(d1);
        // NaN and infinity compare false, so they are excluded
        cv::Mat valid;
        cv::compare(d1_abs, std::numeric_limits<double>::max(), valid, cv::CMP_LE);

        if (auto_range)
        {
            if (cv::countNonZero(valid) > 0)
            {
                cv::minMaxLoc(d1, &min_val, &max_val, NULL, NULL, valid);
            }
            else
            {
                min_val = 0.0;
                max_val = 0.0;
            }
        }

        double scale = (max_val > min_val) ? 255.0 / (max_val - min_val) : 0.0;
        cv::Mat d1_finite = d1.clone();
        d1_finite.setTo(cv::Scalar(min_val), ~valid);
        cv::Mat out1;
        d1_finite.convertTo(out1, CV_8U, scale, -min_val * scale);
        out1.setTo(cv::Scalar(0), ~valid);
        out = out1.reshape(mat.channels());
    }

    if (colormap >= 0)
    {
        cv::Mat colored;
        cv::applyColorMap(out, colored, colormap);
        return colored;
    }

    return out;
}

#endif
} // namespace Util
} // namespace Companion
} // namespace RobotRaconteur
