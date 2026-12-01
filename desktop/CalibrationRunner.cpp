#include "HandEyeCalibration.h"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <cstdio>
#endif

namespace
{
    struct Settings
    {
        int mode, rotation, degrees, optimize, columns, rows, recalculate;
        double squareSize;
    };

    std::string readLine()
    {
        std::string line;
        if (!std::getline(std::cin, line))
        {
            throw std::runtime_error("Incomplete calibration input.");
        }
        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }
        return line;
    }

    template<class Stream>
    bool atEnd(Stream& input)
    {
        return (input >> std::ws).eof();
    }

    bool isFlag(int value)
    {
        return value == 0 || value == 1;
    }

    Settings readSettings()
    {
        Settings settings{};
        std::istringstream input(readLine());
        if (!(input >> settings.mode >> settings.rotation >> settings.degrees >> settings.optimize
                    >> settings.columns >> settings.rows >> settings.squareSize >> settings.recalculate)
            || !atEnd(input) || !isFlag(settings.mode) || !isFlag(settings.rotation)
            || !isFlag(settings.degrees) || !isFlag(settings.optimize) || !isFlag(settings.recalculate)
            || settings.columns < 3 || settings.rows < 3
            || settings.columns > 100 || settings.rows > 100
            || !std::isfinite(settings.squareSize) || settings.squareSize <= 0)
        {
            throw std::runtime_error("Invalid calibration settings.");
        }
        return settings;
    }

    // std::filesystem handles Unicode Windows paths. OpenCV reads the contents in memory.
    std::string readFile(const std::string& path)
    {
        std::ifstream file(std::filesystem::u8path(path), std::ios::binary);
        if (!file)
        {
            throw std::runtime_error("Cannot open file.");
        }
        return { std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>() };
    }

    void setIntrinsics(HandEyeCalibration& calibration, const std::string& path, bool recalculate)
    {
        if (recalculate)
        {
            calibration.setCameraIntrinsicAndDist({}, {}, true);
            return;
        }

        cv::Mat matrix, distortion;
        try
        {
            cv::FileStorage file(readFile(path), cv::FileStorage::READ | cv::FileStorage::MEMORY);
            if (file.isOpened())
            {
                file["cameraIntrinsics"] >> matrix;
                file["cameraDistCoeffs"] >> distortion;
            }
        }
        catch (const std::exception& error)
        {
            throw std::runtime_error(std::string("Cannot read camera intrinsics: ") + error.what());
        }
        if (matrix.rows != 3 || matrix.cols != 3 || matrix.channels() != 1
            || distortion.total() != 5 || distortion.channels() != 1
            || (distortion.rows != 1 && distortion.cols != 1)
            || !cv::checkRange(matrix) || !cv::checkRange(distortion))
        {
            throw std::runtime_error("Intrinsics require a 3x3 cameraIntrinsics matrix and five cameraDistCoeffs values.");
        }

        matrix.convertTo(matrix, CV_64F);
        distortion.reshape(1, 1).convertTo(distortion, CV_64F);
        if (matrix.at<double>(0, 0) <= 0 || matrix.at<double>(1, 1) <= 0
            || std::abs(matrix.at<double>(2, 0)) > 1e-9 || std::abs(matrix.at<double>(2, 1)) > 1e-9
            || std::abs(matrix.at<double>(2, 2) - 1) > 1e-9)
        {
            throw std::runtime_error("Invalid focal lengths or last row in the camera intrinsics matrix.");
        }
        std::array<std::array<double, 3>, 3> camera{};
        std::array<double, 5> coefficients{};
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
            {
                camera[row][column] = matrix.at<double>(row, column);
            }
        }
        for (int column = 0; column < 5; ++column)
        {
            coefficients[column] = distortion.at<double>(0, column);
        }
        calibration.setCameraIntrinsicAndDist(camera, coefficients);
    }

    std::vector<HandEyeCalibration::CalibrateData> loadSamples(std::vector<cv::Mat>& images)
    {
        std::istringstream countInput(readLine());
        int count = 0;
        if (!(countInput >> count) || count < 3 || !atEnd(countInput))
        {
            throw std::runtime_error("At least three image and pose pairs are required.");
        }
        std::vector<HandEyeCalibration::CalibrateData> samples(count);
        images.reserve(count);
        for (int i = 0; i < count; ++i)
        {
            const auto label = "Sample " + std::to_string(i + 1) + ": ";
            auto& sample = samples[i];
            std::istringstream poseInput(readLine());
            auto& pose = sample.pose;
            for (double* value : { &pose.x, &pose.y, &pose.z, &pose.rx, &pose.ry, &pose.rz })
            {
                if (!(poseInput >> *value) || !std::isfinite(*value))
                {
                    throw std::runtime_error(label + "invalid pose.");
                }
            }
            if (!atEnd(poseInput))
            {
                throw std::runtime_error(label + "expected six pose values.");
            }
            const std::string path = readLine();
            cv::Mat image;
            try
            {
                const std::string bytes = readFile(path);
                if (!bytes.empty() && bytes.size() <= static_cast<size_t>(std::numeric_limits<int>::max()))
                {
                    const cv::Mat buffer(1, static_cast<int>(bytes.size()), CV_8U, const_cast<char*>(bytes.data()));
                    image = cv::imdecode(buffer, cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
                }
            }
            catch (const std::exception& error)
            {
                throw std::runtime_error(label + error.what());
            }
            if (image.empty())
            {
                throw std::runtime_error(label + "cannot decode image.");
            }
            if (!images.empty() && image.size() != images.front().size())
            {
                throw std::runtime_error(label + "image resolution differs from the first sample.");
            }
            images.push_back(image.isContinuous() ? image : image.clone());
            sample.img.width = image.cols;
            sample.img.height = image.rows;
            sample.img.channel = 1;
            sample.img.image_data = images.back().data;
        }
        return samples;
    }

    template<typename Values>
    void report(const char* key, const Values& values)
    {
        std::cout << "HEC\t" << key;
        for (const auto value : values)
        {
            std::cout << '\t' << value;
        }
        std::cout << '\n';
    }
}

int main()
{
#ifdef _WIN32
    // Binary pipes preserve UTF-8 and give the protocol the same line endings on every platform.
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    std::locale::global(std::locale::classic());
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    try
    {
        const auto settings = readSettings();
        const auto intrinsics = readLine();
        HandEyeCalibration calibration;
        setIntrinsics(calibration, intrinsics, settings.recalculate != 0);
        calibration.setChessboardParams({ settings.columns, settings.rows }, settings.squareSize);
        calibration.setRotationType(static_cast<RotationType>(settings.rotation));
        {
            std::vector<cv::Mat> images;
            const auto samples = loadSamples(images);
            if (!calibration.readCalibrateData(samples, settings.degrees != 0))
            {
                throw std::runtime_error("Cannot load calibration samples.");
            }
        }
        const bool success = calibration.calibrate(static_cast<HandEyeType>(settings.mode), settings.optimize != 0);
        report("VALID", calibration.GetValidImgIndex());
        if (!success)
        {
            throw std::runtime_error(calibration.GetErrorMessage());
        }

        const auto matrix = calibration.GetHandEyeMatrix();
        const auto maximumError = calibration.GetCalibrateError(CalibrateErrorType::MAX_DIFF_ERROR);
        const auto meanError = calibration.GetCalibrateError(CalibrateErrorType::MEAN_DIFF_ERROR);
        const double reprojection = calibration.GetReprojectionError();
        std::array<double, 16> elements{};
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                elements[4 * row + column] = matrix[row][column];
            }
        }
        report("MATRIX", elements);
        report("MAX", maximumError);
        report("MEAN", meanError);
        report("REPROJECTION", std::array<double, 1>{ reprojection });
        return 0;
    }
    catch (const std::exception& error)
    {
        std::string message = error.what();
        for (auto& character : message)
        {
            if (character == '\t' || character == '\r' || character == '\n')
            {
                character = ' ';
            }
        }
        report("ERROR", std::array<std::string, 1>{ message });
        return 1;
    }
}
