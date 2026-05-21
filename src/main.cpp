#include <QApplication>
#include <QCommandLineParser>
#include <QMessageBox>

#include "CalibrationWindow.h"
#include "Config.h"

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);
    QCommandLineParser parser;
    parser.setApplicationDescription("LiDAR-camera manual extrinsic calibration UI");
    parser.addHelpOption();
    parser.addOption({{"c", "config"}, "Path to camera config file.", "config", "config/camera.yaml"});
    parser.process(app);

    try {
        const auto config = loadCameraConfig(parser.value("config"));
        CalibrationWindow window(config);
        window.show();
        return app.exec();
    } catch (const std::exception& error) {
        QMessageBox::critical(nullptr, "配置加载失败", error.what());
        return 1;
    }
}

