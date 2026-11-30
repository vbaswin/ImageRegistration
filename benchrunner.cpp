#include "benchrunner.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QStandardPaths>
#include <QTextStream>

#include <cstdio>

#include "dataloader.h"
#include "registration/dentalregistrationengine.h"

namespace {

QJsonArray matrixJson(vtkMatrix4x4 *m)
{
    QJsonArray a;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            a.append(m->GetElement(r, c));
        }
    }
    return a;
}

void say(const QString &text)
{
    std::fprintf(stdout, "%s\n", text.toUtf8().constData());
    std::fflush(stdout);
}

}  // namespace

int runBench(const QStringList &args)
{
    QString casesPath, outPath, device = "auto";
    int threads = 0;
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == "--bench" && i + 1 < args.size()) {
            casesPath = args[++i];
        } else if (args[i] == "--out" && i + 1 < args.size()) {
            outPath = args[++i];
        } else if (args[i] == "--device" && i + 1 < args.size()) {
            device = args[++i].toLower();
        } else if (args[i] == "--threads" && i + 1 < args.size()) {
            threads = args[++i].toInt();
        }
    }
    QFile f(casesPath);
    if (casesPath.isEmpty() || !f.open(QIODevice::ReadOnly)) {
        say("bench: cannot read " + casesPath);
        return 2;
    }
    const QJsonObject root = QJsonDocument::fromJson(f.readAll()).object();
    const QJsonArray cases = root.value("cases").toArray();
    if (outPath.isEmpty()) {
        outPath = root.value("out").toString("bench_results.json");
        // A relative name sits next to the cases file, not in the working folder.
        if (QFileInfo(outPath).isRelative()) {
            outPath = QFileInfo(casesPath).dir().filePath(outPath);
        }
    }

    ImageRegistration::RegistrationSettings settings;
    const QDir appDir(QCoreApplication::applicationDirPath());
    settings.modelDirectory = appDir.filePath("dentalseg").toStdString();
    settings.runtimeDirectory = QCoreApplication::applicationDirPath().toStdString();
    QString cache = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    if (cache.isEmpty()) {
        cache = appDir.filePath("cache");
    }
    settings.cacheDirectory = QDir(cache).filePath("dentalseg-cache").toStdString();
    QDir().mkpath(QString::fromStdString(settings.cacheDirectory));
    settings.device = device == "cpu"   ? ImageRegistration::ComputeDevice::CpuOnly
                      : device == "gpu" ? ImageRegistration::ComputeDevice::GpuOnly
                                        : ImageRegistration::ComputeDevice::Auto;
    settings.cpuThreads = threads;

    ImageRegistration::DentalRegistrationEngine engine;
    QJsonArray results;
    for (const QJsonValue &cv : cases) {
        const QJsonObject c = cv.toObject();
        const QString name = c.value("name").toString();
        QJsonObject r;
        r["name"] = name;
        say("bench: " + name);

        DataLoader loader;
        QString error;
        const QVector<DicomSeriesInfo> series = loader.scanDicomFolder(c.value("dicom").toString(), &error);
        int pick = -1;
        const QString uid = c.value("series_uid").toString();
        const int index = c.value("series_index").toInt(-1);
        for (int i = 0; i < series.size(); ++i) {
            if (!uid.isEmpty() && series[i].uid == uid) {
                pick = i;
            }
        }
        if (pick < 0 && index >= 0 && index < series.size()) {
            pick = index;
        }
        if (pick < 0 && uid.isEmpty()) {
            // No choice given: the largest series on disk (bench only; the app
            // asks). Bytes, not file count: a multi-frame volume is one file.
            for (int i = 0; i < series.size(); ++i) {
                if (pick < 0 || series[i].bytes > series[pick].bytes) {
                    pick = i;
                }
            }
        }
        if (pick < 0 || !loader.loadDicomSeries(series[pick], &error) ||
            !loader.loadStl(c.value("stl").toString())) {
            r["success"] = false;
            r["message"] = "load failed: " + error;
            results.append(r);
            continue;
        }
        r["series"] = series[pick].label;
        r["series_uid"] = series[pick].uid;
        r["geometry"] = loader.geometryReport();

        ImageRegistration::RegistrationInput input;
        input.sourceStl = loader.getStlData();
        input.targetImage = loader.getDicomDataNoFilter();
        input.indexToLps = loader.indexToLps();
        input.jaw = c.value("jaw").toString().toLower().startsWith("u") ? ImageRegistration::Jaw::Upper
                                                                         : ImageRegistration::Jaw::Lower;
        ImageRegistration::RegistrationSettings s = settings;
        s.stlAsLoaded = c.value("stl_as_loaded").toBool(false);
        // Optional overrides, per case or for the whole file, to compare
        // settings without rebuilding: crown depth and TEASER voxel size (mm).
        const double depth = c.value("crown_depth_mm").toDouble(root.value("crown_depth_mm").toDouble(0.0));
        if (depth > 0.0) {
            s.crowns.crownDepthMm = depth;
        }
        const double voxel = c.value("teaser_voxel_mm").toDouble(root.value("teaser_voxel_mm").toDouble(0.0));
        if (voxel > 0.0) {
            s.teaserVoxelMm = voxel;
        }
        // Locating pass: tiles grown from the teeth (default) or every tile.
        const QJsonValue grow = c.contains("locate_grow") ? c.value("locate_grow") : root.value("locate_grow");
        if (grow.isBool()) {
            s.crowns.locateGrow = grow.toBool();
        }
        // Locating tiles: "teeth" (centred on the teeth, default) or "grid"
        // (the whole-scan grid grown from the teeth, before 2026-11-30).
        const QJsonValue mode = c.contains("locate_mode") ? c.value("locate_mode") : root.value("locate_mode");
        if (mode.isString()) {
            s.crowns.locateCentred = mode.toString() != "grid";
        }
        // Multi-start ICP: "start_grid" "old" (default, 27 starts) or "dense"
        // (2026-11-27 experiment); "screen_iterations" 0 refines every dense start fully.
        const QJsonValue grid = c.contains("start_grid") ? c.value("start_grid") : root.value("start_grid");
        if (grid.isString()) {
            s.multiStart.dense = grid.toString() != "old";
        }
        const QJsonValue screen =
            c.contains("screen_iterations") ? c.value("screen_iterations") : root.value("screen_iterations");
        if (screen.isDouble()) {
            s.multiStart.screenIterations = screen.toInt();
        }
        // Stage 4b wide search (default on) and the Stage 6 ICP: "final_icp"
        // "fast" (default: one KD-tree per cloud, parallel searches) or "pcl".
        const QJsonValue wide = c.contains("wide_search") ? c.value("wide_search") : root.value("wide_search");
        if (wide.isBool()) {
            s.wideSearch.enabled = wide.toBool();
        }
        const QJsonValue finalIcp = c.contains("final_icp") ? c.value("final_icp") : root.value("final_icp");
        if (finalIcp.isString()) {
            s.fastFinalIcp = finalIcp.toString() != "pcl";
        }
        r["wide_search"] = s.wideSearch.enabled;
        r["final_icp"] = s.fastFinalIcp ? "fast" : "pcl";
        r["crown_depth_mm"] = s.crowns.crownDepthMm;
        r["teaser_voxel_mm"] = s.teaserVoxelMm;
        r["locate_grow"] = s.crowns.locateGrow;
        r["locate_mode"] = s.crowns.locateCentred ? "teeth" : "grid";
        r["start_grid"] = s.multiStart.dense ? "dense" : "old";
        r["screen_iterations"] = s.multiStart.screenIterations;
        const ImageRegistration::RegistrationResult res = engine.registerStlToImage(input, s);

        r["success"] = res.success;
        r["message"] = QString::fromStdString(res.message);
        r["confident"] = res.confident;
        QJsonArray reasons;
        for (const std::string &x : res.reasons) {
            reasons.append(QString::fromStdString(x));
        }
        r["reasons"] = reasons;
        r["path"] = QString::fromStdString(res.path);
        r["device"] = QString::fromStdString(res.device);
        r["model_hash"] = QString::fromStdString(res.modelHash);
        r["stl_to_lps"] = matrixJson(res.stlToLps);
        r["stl_to_data"] = matrixJson(res.stlToData);
        QJsonObject sc;
        sc["residual_rms_mm"] = res.scores.residualRmsMm;
        sc["residual_p50_mm"] = res.scores.residualP50Mm;
        sc["within_05_percent"] = res.scores.within05;
        sc["crown_points"] = res.scores.crownPoints;
        sc["surface_level"] = res.scores.surfaceLevel;
        sc["crown_top_mm3"] = res.scores.crownTopMm3;
        r["scores"] = sc;
        QJsonObject tm;
        for (const auto &t : res.timings) {
            tm[QString::fromStdString(t.first)] = t.second;
        }
        r["timings_s"] = tm;
        r["stl_summary"] = QString::fromStdString(res.stlSummary);
        r["volume_summary"] = QString::fromStdString(res.volumeSummary);
        r["ai_summary"] = QString::fromStdString(res.aiSummary);
        // STL bounding-box centre, so poses can be compared at the crowns.
        double b[6];
        loader.getStlData()->GetBounds(b);
        r["stl_center"] = QJsonArray{0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3]), 0.5 * (b[4] + b[5])};
        results.append(r);
        say(QString("bench: %1 -> %2").arg(name, QString::fromStdString(res.message)));
    }
    QJsonObject out;
    out["created"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    out["device_option"] = device;
    out["threads_option"] = threads;
    out["results"] = results;
    QFile o(outPath);
    if (!o.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        say("bench: cannot write " + outPath);
        return 3;
    }
    o.write(QJsonDocument(out).toJson(QJsonDocument::Indented));
    say("bench: wrote " + outPath);
    return 0;
}
