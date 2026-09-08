#include "flight_channels.h"

#include <cctype>
#include <fstream>
#include <iostream>
#include <sstream>

using namespace std;

bool read_flight_channels(const string& filepath, vector<FlightChannel>& channels)
{
    ifstream f(filepath);
    if (!f.is_open()) {
        cerr << "[CONFIG] Cannot open flight channel config: " << filepath << endl;
        return false;
    }

    string line;
    int line_no = 0;
    while (getline(f, line)) {
        line_no++;
        size_t pos = line.find('#');
        if (pos != string::npos) line = line.substr(0, pos);
        while (!line.empty() && isspace((unsigned char)line.front())) line.erase(0, 1);
        while (!line.empty() && isspace((unsigned char)line.back())) line.pop_back();
        if (line.empty()) continue;

        istringstream iss(line);
        FlightChannel ch;
        string key, label, unit;
        int decimals = 2, hero = 0, enabled = 1;
        if (!(iss >> key >> label >> unit >> decimals >> hero >> enabled)) {
            cerr << "[WARN] Flight channel line " << line_no << " parse error, skipping." << endl;
            continue;
        }
        if (key.empty() || label.empty()) {
            cerr << "[WARN] Flight channel line " << line_no << " empty key/label, skipping." << endl;
            continue;
        }
        if (decimals < 0) decimals = 0;
        if (decimals > 4) decimals = 4;

        ch.key      = key;
        ch.label    = label;
        ch.unit     = unit;
        ch.decimals = decimals;
        ch.hero     = (hero != 0);
        ch.enabled  = (enabled != 0);
        channels.push_back(ch);
    }
    f.close();
    cout << "[CONFIG] Loaded " << channels.size() << " flight channels." << endl;
    return !channels.empty();
}
