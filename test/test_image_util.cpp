#include <RobotRaconteurCompanion/Util/ImageUtil.h>

#include <gtest/gtest.h>

#include <array>
#include <vector>

namespace RRC_Util = RobotRaconteur::Companion::Util;

void compare_mat(const cv::Mat& img1, const cv::Mat& img2, bool compare_data = true)
{
    ASSERT_EQ(img1.cols, img2.cols);
    ASSERT_EQ(img1.rows, img2.rows);
    ASSERT_EQ(img1.step[0], img2.step[0]);
    ASSERT_EQ(img1.type(), img2.type());
    if (compare_data)
    {
        ASSERT_EQ(memcmp(img1.data, img2.data, img1.total() * img1.elemSize()), 0);
    }
}

void compare_image_info(const com::robotraconteur::image::ImageInfoPtr& info1, const cv::Mat& mat2,
                        com::robotraconteur::image::ImageEncoding::ImageEncoding expected_encoding)
{
    ASSERT_EQ(info1->width, mat2.cols);
    ASSERT_EQ(info1->height, mat2.rows);
    ASSERT_EQ(info1->step, mat2.step[0]);
    ASSERT_EQ(info1->encoding, expected_encoding);
}

void compare_image_info_no_step(const com::robotraconteur::image::ImageInfoPtr& info1, const cv::Mat& mat2,
                                com::robotraconteur::image::ImageEncoding::ImageEncoding expected_encoding)
{
    ASSERT_EQ(info1->width, mat2.cols);
    ASSERT_EQ(info1->height, mat2.rows);
    ASSERT_EQ(info1->encoding, expected_encoding);
}

void compare_image_bytes(const com::robotraconteur::image::ImagePtr& img1, const cv::Mat& img2)
{
    ASSERT_EQ(img1->data->size(), img2.total() * img2.elemSize());
    ASSERT_EQ(memcmp(img1->data->data(), img2.data, img2.total() * img2.elemSize()), 0);
}

void compare_image_bytes_cvt_color(const com::robotraconteur::image::ImagePtr& img1, const cv::Mat& img2, int cvt_color)
{
    cv::Mat img2_cvt;
    cv::cvtColor(img2, img2_cvt, cvt_color);
    ASSERT_EQ(img1->data->size(), img2_cvt.total() * img2_cvt.elemSize());
    ASSERT_EQ(memcmp(img1->data->data(), img2_cvt.data, img2_cvt.total() * img2_cvt.elemSize()), 0);
}

void run_image_test(const cv::Mat& img, com::robotraconteur::image::ImageEncoding::ImageEncoding encoding,
                    int cvt_color = -1)
{
    // Convert to ImagePtr
    auto img_ptr = RRC_Util::MatToImage(img, encoding);

    // Check image_info
    compare_image_info(img_ptr->image_info, img, encoding);

    if (cvt_color != -1)
    {
        // Compare bytes
        compare_image_bytes_cvt_color(img_ptr, img, cvt_color);
    }
    else
    {
        // Compare bytes
        compare_image_bytes(img_ptr, img);
    }

    // Convert back
    auto img2 = RRC_Util::ImageToMat(img_ptr);

    // Compare images
    compare_mat(img, img2);
}

// cspell: ignore IMWRITE randu

TEST(ImageUtil, TestImageUtil_BGR)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC3);
    cv::randu(img, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::bgr888);
}

TEST(ImageUtil, TestImageUtil_RGB)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC3);
    cv::randu(img, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::rgb888, cv::COLOR_BGR2RGB);
}

TEST(ImageUtil, TestImageUtil_RGBA)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC4);
    cv::randu(img, cv::Scalar(0, 0, 0, 0), cv::Scalar(255, 255, 255, 255));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::rgba8888, cv::COLOR_BGRA2RGBA);
}

TEST(ImageUtil, TestImageUtil_BGRA)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC4);
    cv::randu(img, cv::Scalar(0, 0, 0, 0), cv::Scalar(255, 255, 255, 255));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::bgra8888);
}

TEST(ImageUtil, TestImageUtil_Mono8)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC1);
    cv::randu(img, cv::Scalar(0), cv::Scalar(255));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono8);
}

TEST(ImageUtil, TestImageUtil_Mono16)
{
    // Populate random image
    cv::Mat img(100, 110, CV_16UC1);
    cv::randu(img, cv::Scalar(0), cv::Scalar(65535));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono16);
    run_image_test(img, com::robotraconteur::image::ImageEncoding::depth_u16);
}

TEST(ImageUtil, TestImageUtil_Mono32)
{
    // Populate random image
    cv::Mat img(100, 110, CV_32SC1);
    cv::randu(img, cv::Scalar(INT_MIN), cv::Scalar(INT_MAX));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono32);
    run_image_test(img, com::robotraconteur::image::ImageEncoding::depth_u32);
}

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 4
TEST(ImageUtil, TestImageUtil_MonoF16)
{
    // Populate random image
    cv::Mat img(100, 110, CV_16FC1);
    cv::randu(img, cv::Scalar(-1.0), cv::Scalar(1.0));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono_f16);
}
#endif

TEST(ImageUtil, TestImageUtil_MonoF32)
{
    // Populate random image
    cv::Mat img(100, 110, CV_32FC1);
    cv::randu(img, cv::Scalar(-1.0), cv::Scalar(1.0));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono_f32);
    run_image_test(img, com::robotraconteur::image::ImageEncoding::depth_f32);
}

TEST(ImageUtil, TestImageUtil_MonoF64)
{
    // Populate random image
    cv::Mat img(100, 110, CV_64FC1);
    cv::randu(img, cv::Scalar(-1.0), cv::Scalar(1.0));

    run_image_test(img, com::robotraconteur::image::ImageEncoding::mono_f64);
    run_image_test(img, com::robotraconteur::image::ImageEncoding::depth_f64);
}

TEST(ImageUtil, TestImageUtil_PaddedMat)
{
    // ROI of a wider Mat: rows are padded (step[0] > cols * elemSize)
    cv::Mat big(100, 130, CV_8UC3);
    cv::randu(big, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    cv::Mat img = big(cv::Rect(0, 0, 110, 100));
    ASSERT_FALSE(img.isContinuous());

    auto img_ptr = RRC_Util::MatToImage(img, com::robotraconteur::image::ImageEncoding::bgr888);
    ASSERT_EQ(img_ptr->image_info->width, 110U);
    ASSERT_EQ(img_ptr->image_info->height, 100U);
    ASSERT_EQ(img_ptr->image_info->step, 110U * 3U);
    ASSERT_EQ(img_ptr->data->size(), 110U * 3U * 100U);

    cv::Mat img_continuous = img.clone();
    compare_image_bytes(img_ptr, img_continuous);

    auto img2 = RRC_Util::ImageToMat(img_ptr);
    compare_mat(img_continuous, img2);
}

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 3

void run_image_test_compressed(const cv::Mat& img, const std::string& ext, bool compare_data = true,
                               const std::vector<int>& params = std::vector<int>())
{
    // Convert to CompressedImagePtr
    auto img_ptr = RRC_Util::MatToCompressedImage(ext, img, params);

    // Check image_info
    compare_image_info_no_step(img_ptr->image_info, img, com::robotraconteur::image::ImageEncoding::compressed);

    // Convert back
    auto img2 = RRC_Util::CompressedImageToMat(img_ptr);

    // Compare images
    compare_mat(img, img2, compare_data);
}

TEST(ImageUtil, TestImageUtilCompressed_JPEG)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC3);
    cv::randu(img, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    run_image_test_compressed(img, "*.jpg", false);
}

TEST(ImageUtil, TestImageUtilCompressed_PNG)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC3);
    cv::randu(img, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    run_image_test_compressed(img, "*.png", true);
}

TEST(ImageUtil, TestImageUtilCompressed_JPEG_75percent)
{
    // Populate random image
    cv::Mat img(100, 110, CV_8UC3);
    cv::randu(img, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    run_image_test_compressed(img, "*.jpg", false, {cv::IMWRITE_JPEG_QUALITY, 75});
}
#endif

namespace rr_image = com::robotraconteur::image;

// cspell: ignore rggb bggr gbrg grbg COLORMAP Xiris mosaiced

TEST(ImageUtil, TestImageUtil_RGBA16)
{
    cv::Mat img(100, 110, CV_16UC4);
    cv::randu(img, cv::Scalar::all(0), cv::Scalar::all(65535));

    run_image_test(img, rr_image::ImageEncoding::rgba16_16_16_16, cv::COLOR_BGRA2RGBA);
}

TEST(ImageUtil, TestImageUtil_BGRA16)
{
    cv::Mat img(100, 110, CV_16UC4);
    cv::randu(img, cv::Scalar::all(0), cv::Scalar::all(65535));

    run_image_test(img, rr_image::ImageEncoding::bgra16_16_16_16);
}

TEST(ImageUtil, TestImageUtil_BayerRaw)
{
    cv::Mat img(100, 110, CV_8UC1);
    cv::randu(img, cv::Scalar(0), cv::Scalar(255));

    run_image_test(img, rr_image::ImageEncoding::bayer_rggb8888);
    run_image_test(img, rr_image::ImageEncoding::bayer_bggr8888);
    run_image_test(img, rr_image::ImageEncoding::bayer_gbrg8888);
    run_image_test(img, rr_image::ImageEncoding::bayer_grbg8888);
}

TEST(ImageUtil, TestImageUtil_DepthSigned)
{
    cv::Mat img16(100, 110, CV_16SC1);
    cv::randu(img16, cv::Scalar(-32768), cv::Scalar(32767));
    run_image_test(img16, rr_image::ImageEncoding::depth_i16);

    cv::Mat img32(100, 110, CV_32SC1);
    cv::randu(img32, cv::Scalar(INT_MIN), cv::Scalar(INT_MAX));
    run_image_test(img32, rr_image::ImageEncoding::depth_i32);
}

TEST(ImageUtil, TestImageUtil_UnsupportedEncodings)
{
    cv::Mat img(10, 11, CV_32SC1, cv::Scalar(0));
    ASSERT_THROW(RRC_Util::MatToImage(img, rr_image::ImageEncoding::depth_u64),
                 RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToImage(img, rr_image::ImageEncoding::compressed),
                 RobotRaconteur::InvalidArgumentException);
    // Wrong Mat type for encoding
    ASSERT_THROW(RRC_Util::MatToImage(img, rr_image::ImageEncoding::mono16), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToImage(cv::Mat(), rr_image::ImageEncoding::mono8),
                 RobotRaconteur::InvalidArgumentException);
}

TEST(ImageUtil, TestImageUtil_NullData)
{
    cv::Mat img(10, 11, CV_8UC1, cv::Scalar(5));
    auto img_ptr = RRC_Util::MatToImage(img, rr_image::ImageEncoding::mono8);
    img_ptr->data.reset();
    ASSERT_THROW(RRC_Util::ImageToMat(img_ptr), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::ImageToMatShallow(img_ptr), RobotRaconteur::InvalidArgumentException);

    auto img_ptr2 = RRC_Util::MatToImage(img, rr_image::ImageEncoding::mono8);
    img_ptr2->image_info->step = 5; // smaller than the row size
    ASSERT_THROW(RRC_Util::ImageToMat(img_ptr2), RobotRaconteur::InvalidArgumentException);

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 3
    auto c_img = RRC_Util::MatToCompressedImage(".png", img);
    c_img->data.reset();
    ASSERT_THROW(RRC_Util::CompressedImageToMat(c_img), RobotRaconteur::InvalidArgumentException);
#endif
}

template <typename T>
void run_padded_step_test(int mat_type, rr_image::ImageEncoding::ImageEncoding encoding)
{
    // Image with padded rows, like the Xiris WeldSDK widthStep
    cv::Mat expected(10, 11, mat_type);
    cv::randu(expected, cv::Scalar(0), cv::Scalar(1000));

    size_t row_bytes = expected.cols * expected.elemSize();
    size_t step = row_bytes + 3 * sizeof(T);

    rr_image::ImagePtr img(new rr_image::Image());
    rr_image::ImageInfoPtr image_info(new rr_image::ImageInfo());
    img->image_info = image_info;
    img->image_info->width = expected.cols;
    img->image_info->height = expected.rows;
    img->image_info->step = (uint32_t)step;
    img->image_info->encoding = encoding;
    img->data = RobotRaconteur::AllocateRRArray<uint8_t>(step * expected.rows);
    memset(img->data->data(), 0xAB, img->data->size());
    for (int r = 0; r < expected.rows; r++)
    {
        memcpy(img->data->data() + r * step, expected.ptr(r), row_bytes);
    }

    cv::Mat mat = RRC_Util::ImageToMat(img);
    compare_mat(expected, mat);

    cv::Mat mat_shallow = RRC_Util::ImageToMatShallow(img);
    ASSERT_EQ(mat_shallow.data, img->data->data());
    ASSERT_EQ(mat_shallow.step[0], step);
    ASSERT_EQ(cv::norm(mat_shallow, expected, cv::NORM_INF), 0.0);
}

TEST(ImageUtil, TestImageUtil_PaddedStep)
{
    run_padded_step_test<uint16_t>(CV_16UC1, rr_image::ImageEncoding::mono16);
    run_padded_step_test<double>(CV_64FC1, rr_image::ImageEncoding::mono_f64);
}

TEST(ImageUtil, TestImageUtil_Shallow)
{
    cv::Mat img16(100, 110, CV_16UC1);
    cv::randu(img16, cv::Scalar(0), cv::Scalar(65535));
    auto img16_ptr = RRC_Util::MatToImage(img16, rr_image::ImageEncoding::mono16);
    cv::Mat shallow16 = RRC_Util::ImageToMatShallow(img16_ptr);
    ASSERT_EQ(shallow16.data, img16_ptr->data->data());
    compare_mat(img16, shallow16);

    // rgb888 needs a channel swap: the input must not be modified
    cv::Mat img_rgb(100, 110, CV_8UC3);
    cv::randu(img_rgb, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    auto rgb_ptr = RRC_Util::MatToImage(img_rgb, rr_image::ImageEncoding::rgb888);
    std::vector<uint8_t> rgb_bytes(rgb_ptr->data->data(), rgb_ptr->data->data() + rgb_ptr->data->size());
    cv::Mat shallow_rgb = RRC_Util::ImageToMatShallow(rgb_ptr);
    cv::Mat deep_rgb = RRC_Util::ImageToMat(rgb_ptr);
    ASSERT_NE(shallow_rgb.data, rgb_ptr->data->data());
    ASSERT_EQ(memcmp(rgb_bytes.data(), rgb_ptr->data->data(), rgb_bytes.size()), 0);
    compare_mat(img_rgb, shallow_rgb);
    compare_mat(img_rgb, deep_rgb);
}

TEST(ImageUtil, TestImageUtil_BayerToBGR)
{
    // Uniform color mosaiced with each pattern, then debayered
    const uint8_t b = 10, g = 100, r = 200;
    struct Pattern
    {
        rr_image::ImageEncoding::ImageEncoding encoding;
        std::array<uint8_t, 4> p; // row 0 col 0, row 0 col 1, row 1 col 0, row 1 col 1
    };
    const std::vector<Pattern> patterns = {{rr_image::ImageEncoding::bayer_rggb8888, {{r, g, g, b}}},
                                           {rr_image::ImageEncoding::bayer_bggr8888, {{b, g, g, r}}},
                                           {rr_image::ImageEncoding::bayer_gbrg8888, {{g, b, r, g}}},
                                           {rr_image::ImageEncoding::bayer_grbg8888, {{g, r, b, g}}}};

    for (const auto& pattern : patterns)
    {
        cv::Mat raw(20, 22, CV_8UC1);
        for (int i = 0; i < raw.rows; i++)
        {
            for (int j = 0; j < raw.cols; j++)
            {
                raw.at<uint8_t>(i, j) = pattern.p[(i % 2) * 2 + (j % 2)];
            }
        }
        cv::Mat bgr = RRC_Util::BayerToBGR(raw, pattern.encoding);
        ASSERT_EQ(bgr.type(), CV_8UC3);
        cv::Vec3b px = bgr.at<cv::Vec3b>(10, 11);
        EXPECT_NEAR(px[0], b, 2);
        EXPECT_NEAR(px[1], g, 2);
        EXPECT_NEAR(px[2], r, 2);
    }

    ASSERT_THROW(RRC_Util::BayerToBGR(cv::Mat(4, 4, CV_8UC1), rr_image::ImageEncoding::mono8),
                 RobotRaconteur::InvalidArgumentException);
}

TEST(ImageUtil, TestImageUtil_DetectCompressedImageFormat_Invalid)
{
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(RobotRaconteur::RRArrayPtr<uint8_t>()), "");
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(RobotRaconteur::AllocateRRArray<uint8_t>(0)), "");
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(std::vector<uint8_t>(1, 0xFF)), "");
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(std::vector<uint8_t>(100, 0x42)), "");
    std::vector<uint8_t> riff_not_webp = {'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E'};
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(riff_not_webp), "");
}

TEST(ImageUtil, TestImageUtil_CreateCompressedImage)
{
    auto data = RobotRaconteur::AllocateRRArray<uint8_t>(10);
    auto c_img = RRC_Util::CreateCompressedImage(data, 640, 480);
    ASSERT_EQ(c_img->data, data);
    ASSERT_EQ(c_img->image_info->width, 640U);
    ASSERT_EQ(c_img->image_info->height, 480U);
    ASSERT_EQ(c_img->image_info->encoding, rr_image::ImageEncoding::compressed);

    ASSERT_THROW(RRC_Util::CreateCompressedImage(RobotRaconteur::AllocateRRArray<uint8_t>(0), 640, 480),
                 RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::CreateCompressedImage(data, 0, 480), RobotRaconteur::InvalidArgumentException);
}

#if !defined(CV_VERSION_EPOCH) && CV_VERSION_MAJOR >= 3

static bool codec_available(const std::string& ext, int mat_type)
{
    try
    {
        std::vector<uchar> buf;
        return cv::imencode(ext, cv::Mat(4, 4, mat_type, cv::Scalar::all(1)), buf) && !buf.empty();
    }
    catch (cv::Exception&)
    {
        return false;
    }
}

void run_lossless_test(const cv::Mat& img, rr_image::ImageEncoding::ImageEncoding encoding,
                       const std::string& expected_ext)
{
    if (!RRC_Util::IsCompressedImageFormatSupported(expected_ext, img))
    {
        // Older OpenCV versions cannot store some types losslessly, and must throw instead of corrupting the data
        std::cout << "OpenCV " << CV_VERSION << " cannot store type losslessly as " << expected_ext << std::endl;
        ASSERT_THROW(RRC_Util::MatToCompressedImageLossless(img), RobotRaconteur::InvalidArgumentException);
        ASSERT_THROW(RRC_Util::MatToCompressedImage(expected_ext, img), RobotRaconteur::InvalidArgumentException);
        return;
    }

    if (!codec_available(expected_ext, img.type()))
    {
        std::cout << "Skipping lossless test, OpenCV cannot encode " << expected_ext << std::endl;
        return;
    }

    auto img_ptr = RRC_Util::MatToImage(img, encoding);
    com::robotraconteur::sensordata::SensorDataHeaderPtr data_header(
        new com::robotraconteur::sensordata::SensorDataHeader());
    img_ptr->image_info->data_header = data_header;
    img_ptr->image_info->data_header->seqno = 1234;

    auto c_img = RRC_Util::ImageToCompressedImageLossless(img_ptr);
    ASSERT_EQ(RRC_Util::DetectCompressedImageFormat(c_img), expected_ext);
    ASSERT_EQ(c_img->image_info->encoding, rr_image::ImageEncoding::compressed);
    ASSERT_EQ(c_img->image_info->width, (uint32_t)img.cols);
    ASSERT_EQ(c_img->image_info->height, (uint32_t)img.rows);
    ASSERT_EQ(c_img->image_info->data_header, img_ptr->image_info->data_header);

    cv::Mat img2 = RRC_Util::CompressedImageToMat(c_img);
    compare_mat(img, img2);

    auto img_ptr2 = RRC_Util::CompressedImageToImage(c_img);
    ASSERT_EQ(img_ptr2->image_info->encoding, RRC_Util::MatTypeToImageEncoding(img.type()));
    ASSERT_EQ(img_ptr2->image_info->data_header, img_ptr->image_info->data_header);
    compare_mat(img, RRC_Util::ImageToMat(img_ptr2));
}

TEST(ImageUtil, TestImageUtilCompressed_Lossless)
{
    cv::Mat mono16(100, 110, CV_16UC1);
    cv::randu(mono16, cv::Scalar(0), cv::Scalar(65535));
    run_lossless_test(mono16, rr_image::ImageEncoding::mono16, ".png");

    cv::Mat bgr(100, 110, CV_8UC3);
    cv::randu(bgr, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    run_lossless_test(bgr, rr_image::ImageEncoding::bgr888, ".png");

    cv::Mat f32(100, 110, CV_32FC1);
    cv::randu(f32, cv::Scalar(-1000.0), cv::Scalar(1000.0));
    run_lossless_test(f32, rr_image::ImageEncoding::mono_f32, ".tiff");

    cv::Mat f64(100, 110, CV_64FC1);
    cv::randu(f64, cv::Scalar(-1000.0), cv::Scalar(1000.0));
    run_lossless_test(f64, rr_image::ImageEncoding::mono_f64, ".tiff");

    cv::Mat i16(100, 110, CV_16SC1);
    cv::randu(i16, cv::Scalar(-32768), cv::Scalar(32767));
    run_lossless_test(i16, rr_image::ImageEncoding::depth_i16, ".tiff");

    cv::Mat i32(100, 110, CV_32SC1);
    cv::randu(i32, cv::Scalar(INT_MIN), cv::Scalar(INT_MAX));
    run_lossless_test(i32, rr_image::ImageEncoding::depth_i32, ".tiff");
}

TEST(ImageUtil, TestImageUtilCompressed_RGBImage)
{
    // rgb888 images are swapped to BGR before compression, and decode to bgr888
    cv::Mat bgr(100, 110, CV_8UC3);
    cv::randu(bgr, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    auto rgb_ptr = RRC_Util::MatToImage(bgr, rr_image::ImageEncoding::rgb888);
    auto c_img = RRC_Util::ImageToCompressedImage(rgb_ptr, ".png");
    compare_mat(bgr, RRC_Util::CompressedImageToMat(c_img));
}

TEST(ImageUtil, TestImageUtilCompressed_InvalidFormat)
{
    cv::Mat mono16(10, 11, CV_16UC1, cv::Scalar(1000));
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".jpg", mono16), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".webp", mono16), RobotRaconteur::InvalidArgumentException);

    cv::Mat f32(10, 11, CV_32FC1, cv::Scalar(1.5));
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".png", f32), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".jpg", f32), RobotRaconteur::InvalidArgumentException);

    cv::Mat bgra(10, 11, CV_8UC4, cv::Scalar(1, 2, 3, 4));
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".jpg", bgra), RobotRaconteur::InvalidArgumentException);

    cv::Mat bgr(10, 11, CV_8UC3, cv::Scalar(1, 2, 3));
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".xyz", bgr), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToCompressedImage("", bgr), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToCompressedImage(".png", cv::Mat()), RobotRaconteur::InvalidArgumentException);

    cv::Mat f32c3(10, 11, CV_32FC3, cv::Scalar(1, 2, 3));
    ASSERT_THROW(RRC_Util::MatToCompressedImageLossless(f32c3), RobotRaconteur::InvalidArgumentException);

    // Extension spellings are normalized
    ASSERT_TRUE(RRC_Util::IsCompressedImageFormatSupported("*.JPEG", bgr));
    ASSERT_TRUE(RRC_Util::IsCompressedImageFormatSupported("tif", f32));
    ASSERT_EQ(RRC_Util::GetLosslessCompressedImageFormat(mono16), ".png");
    ASSERT_EQ(RRC_Util::GetLosslessCompressedImageFormat(f32), ".tiff");
}

TEST(ImageUtil, TestImageUtilCompressed_DetectFormat)
{
    cv::Mat bgr(10, 11, CV_8UC3);
    cv::randu(bgr, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));

    const std::vector<std::string> exts = {".jpg", ".png", ".bmp", ".tiff", ".webp", ".jp2", ".ppm"};
    for (const auto& ext : exts)
    {
        if (!codec_available(ext, bgr.type()))
        {
            std::cout << "Skipping detect test, OpenCV cannot encode " << ext << std::endl;
            continue;
        }
        auto c_img = RRC_Util::MatToCompressedImage(ext, bgr);
        EXPECT_EQ(RRC_Util::DetectCompressedImageFormat(c_img), ext);
        EXPECT_EQ(RRC_Util::DetectCompressedImageFormat(c_img->data), ext);
    }

    cv::Mat f32(10, 11, CV_32FC1, cv::Scalar(1.5));
    const std::vector<std::string> f_exts = {".pfm", ".exr"};
    for (const auto& ext : f_exts)
    {
        if (!codec_available(ext, f32.type()))
        {
            std::cout << "Skipping detect test, OpenCV cannot encode " << ext << std::endl;
            continue;
        }
        auto c_img = RRC_Util::MatToCompressedImage(ext, f32);
        EXPECT_EQ(RRC_Util::DetectCompressedImageFormat(c_img), ext);
    }
}

TEST(ImageUtil, TestImageUtilCompressed_Flags)
{
    cv::Mat bgr(100, 110, CV_8UC3);
    cv::randu(bgr, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    auto c_img = RRC_Util::MatToCompressedImage(".png", bgr);

    cv::Mat gray = RRC_Util::CompressedImageToMat(c_img, cv::IMREAD_GRAYSCALE);
    ASSERT_EQ(gray.type(), CV_8UC1);
    ASSERT_EQ(gray.cols, bgr.cols);

    auto gray_img = RRC_Util::CompressedImageToImage(c_img, cv::IMREAD_GRAYSCALE);
    ASSERT_EQ(gray_img->image_info->encoding, rr_image::ImageEncoding::mono8);

    // Reduced size decode does not need to match the ImageInfo dimensions. Older OpenCV versions only
    // reduce JPEG images, and OpenCV before 4.5 ignores the reduced flags in imdecode.
    auto c_img_jpg = RRC_Util::MatToCompressedImage(".jpg", bgr);
    cv::Mat reduced = RRC_Util::CompressedImageToMat(c_img_jpg, cv::IMREAD_REDUCED_COLOR_2);
    ASSERT_TRUE(reduced.cols == bgr.cols / 2 || reduced.cols == bgr.cols);
    ASSERT_EQ(reduced.type(), CV_8UC3);

    // Dimension mismatch without reduced flags throws
    c_img->image_info->width = 10;
    ASSERT_THROW(RRC_Util::CompressedImageToMat(c_img), RobotRaconteur::InvalidArgumentException);
}

TEST(ImageUtil, TestImageUtil_MatToDisplayMat)
{
    cv::Mat img(1, 4, CV_16UC1);
    img.at<uint16_t>(0, 0) = 100;
    img.at<uint16_t>(0, 1) = 200;
    img.at<uint16_t>(0, 2) = 300;
    img.at<uint16_t>(0, 3) = 1000;

    cv::Mat disp = RRC_Util::MatToDisplayMat(img, 100, 300);
    ASSERT_EQ(disp.type(), CV_8UC1);
    EXPECT_EQ(disp.at<uint8_t>(0, 0), 0);
    EXPECT_NEAR(disp.at<uint8_t>(0, 1), 128, 1);
    EXPECT_EQ(disp.at<uint8_t>(0, 2), 255);
    EXPECT_EQ(disp.at<uint8_t>(0, 3), 255); // clamped

    // Auto range
    cv::Mat disp_auto = RRC_Util::MatToDisplayMat(img, 0, 0);
    EXPECT_EQ(disp_auto.at<uint8_t>(0, 0), 0);
    EXPECT_EQ(disp_auto.at<uint8_t>(0, 3), 255);

    // NaN and infinity map to 0 and are excluded from the auto range
    cv::Mat f(1, 4, CV_32FC1);
    f.at<float>(0, 0) = 10.0F;
    f.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
    f.at<float>(0, 2) = 20.0F;
    f.at<float>(0, 3) = std::numeric_limits<float>::infinity();
    cv::Mat disp_f = RRC_Util::MatToDisplayMat(f, 0, 0);
    EXPECT_EQ(disp_f.at<uint8_t>(0, 0), 0);
    EXPECT_EQ(disp_f.at<uint8_t>(0, 1), 0);
    EXPECT_EQ(disp_f.at<uint8_t>(0, 2), 255);
    EXPECT_EQ(disp_f.at<uint8_t>(0, 3), 0);

    // Colormap
    cv::Mat disp_color = RRC_Util::MatToDisplayMat(img, 100, 300, cv::COLORMAP_JET);
    ASSERT_EQ(disp_color.type(), CV_8UC3);
    ASSERT_EQ(disp_color.cols, img.cols);

    // 8-bit auto range is unchanged
    cv::Mat img8(5, 6, CV_8UC1, cv::Scalar(42));
    cv::Mat disp8 = RRC_Util::MatToDisplayMat(img8, 0, 0);
    compare_mat(img8, disp8);

    // Display Mats can be JPEG compressed
    ASSERT_NO_THROW(RRC_Util::MatToCompressedImage(".jpg", disp));

    ASSERT_THROW(RRC_Util::MatToDisplayMat(img, 300, 100), RobotRaconteur::InvalidArgumentException);
    ASSERT_THROW(RRC_Util::MatToDisplayMat(cv::Mat(4, 4, CV_16UC4, cv::Scalar::all(0)), 0, 0, cv::COLORMAP_JET),
                 RobotRaconteur::InvalidArgumentException);
}
#endif

int main(int argc, char** argv) // NOLINT
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
