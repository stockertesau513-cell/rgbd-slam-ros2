#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdexcept>

using namespace std;

// 单帧图像信息
struct Frame
{
    double timestamp;
    string path;
};

// 候选关联结果
struct Match
{
    size_t rgbIndex;
    size_t depthIndex;
    double timeDiff;
};

// 读取时间戳文件
vector<Frame> loadFrames(const string& filename)
{
    vector<Frame> frames;
    ifstream file(filename);

    if (!file.is_open())
    {
        throw runtime_error("Cannot open: " + filename);
    }

    string line;

    while (getline(file, line))
    {
        // 跳过注释行与空行
        if (line.empty() || line[0] == '#')
            continue;

        stringstream ss(line);
        Frame frame;

        if (ss >> frame.timestamp >> frame.path)
        {
            frames.push_back(frame);
        }
    }

    return frames;
}

int main()
{
    const string dataset =
        "data/rgbd_dataset_freiburg1_xyz/";

    const double maxTimeDiff = 0.020;

    // 1. 读取数据
    vector<Frame> rgbFrames =
        loadFrames(dataset + "rgb.txt");

    vector<Frame> depthFrames =
        loadFrames(dataset + "depth.txt");

    if (rgbFrames.empty() || depthFrames.empty())
    {
        cerr << "Empty dataset!" << endl;
        return 1;
    }

    cout << "RGB frames: " << rgbFrames.size() << endl;
    cout << "Depth frames: " << depthFrames.size() << endl;

    // 2. 搜索满足时间差阈值的候选配对
    vector<Match> candidates;

    for (size_t i = 0; i < rgbFrames.size(); i++)
    {
        for (size_t j = 0; j < depthFrames.size(); j++)
        {
            double diff = abs(
                rgbFrames[i].timestamp -
                depthFrames[j].timestamp
            );

            if (diff <= maxTimeDiff)
            {
                candidates.push_back({i, j, diff});
            }
        }
    }

    cout << "Candidate matches: "
         << candidates.size() << endl;

    // 3. 按照时间差从小到大排序
    sort(
        candidates.begin(),
        candidates.end(),
        [](const Match& a, const Match& b)
        {
            return a.timeDiff < b.timeDiff;
        }
    );

    // 4. 一对一关联
    vector<bool> rgbUsed(rgbFrames.size(), false);
    vector<bool> depthUsed(depthFrames.size(), false);

    vector<Match> matches;

    for (const auto& candidate : candidates)
    {
        if (!rgbUsed[candidate.rgbIndex] &&
            !depthUsed[candidate.depthIndex])
        {
            matches.push_back(candidate);

            rgbUsed[candidate.rgbIndex] = true;
            depthUsed[candidate.depthIndex] = true;
        }
    }

    // 5. 按照RGB时间戳排序
    sort(
        matches.begin(),
        matches.end(),
        [&](const Match& a, const Match& b)
        {
            return rgbFrames[a.rgbIndex].timestamp <
                   rgbFrames[b.rgbIndex].timestamp;
        }
    );

    // 6. 保存关联结果
    ofstream output("results/associations.txt");
    ofstream csv("results/association_errors.csv");

    if (!output.is_open() || !csv.is_open())
    {
        cerr << "Cannot create output files!" << endl;
        return 1;
    }

    output << fixed << setprecision(6);
    csv << fixed << setprecision(6);

    csv << "Index,RGB_Timestamp,Depth_Timestamp,Time_Diff_ms\n";

    double sum = 0.0;
    double sumSquared = 0.0;
    double maxDiff = 0.0;

    for (size_t i = 0; i < matches.size(); i++)
    {
        const auto& match = matches[i];

        const auto& rgb = rgbFrames[match.rgbIndex];
        const auto& depth = depthFrames[match.depthIndex];

        output << rgb.timestamp << " "
               << rgb.path << " "
               << depth.timestamp << " "
               << depth.path << "\n";

        csv << i << ","
            << rgb.timestamp << ","
            << depth.timestamp << ","
            << match.timeDiff * 1000.0 << "\n";

        sum += match.timeDiff;
        sumSquared += match.timeDiff * match.timeDiff;
        maxDiff = max(maxDiff, match.timeDiff);
    }

    if (matches.empty())
    {
        cerr << "No valid matches!" << endl;
        return 1;
    }

    // 7. 计算评价指标
    double mean = sum / matches.size();

    double rmse =
        sqrt(sumSquared / matches.size());

    double matchRate =
        100.0 * matches.size() / rgbFrames.size();

    cout << fixed << setprecision(6);

    cout << "\n========== Association Results ==========\n";

    cout << "Matched pairs: "
         << matches.size() << endl;

    cout << "Unmatched RGB: "
         << rgbFrames.size() - matches.size() << endl;

    cout << "Unmatched Depth: "
         << depthFrames.size() - matches.size() << endl;

    cout << "RGB match rate: "
         << matchRate << " %" << endl;

    cout << "Mean time difference: "
         << mean * 1000.0 << " ms" << endl;

    cout << "RMSE time difference: "
         << rmse * 1000.0 << " ms" << endl;

    cout << "Max time difference: "
         << maxDiff * 1000.0 << " ms" << endl;

    cout << "\nSaved: results/associations.txt\n";
    cout << "Saved: results/association_errors.csv\n";

    return 0;
}
