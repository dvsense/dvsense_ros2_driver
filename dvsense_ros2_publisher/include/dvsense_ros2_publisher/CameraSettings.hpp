#pragma once

#include <string>

struct Biases {
    int bias_diff;
    int bias_diff_on;
    int bias_diff_off;
    int bias_fo;
    int bias_hpf;
    int bias_refr;

    bool setParams(int bias_diff, int bias_diff_on, int bias_diff_off, int bias_fo, int bias_hpf, int bias_refr) {
        if(bias_diff < -20) {
            this->bias_diff = -20;
        } else if(bias_diff > 20) {
            this->bias_diff = 20;
        } else {
            this->bias_diff = bias_diff;
        }

        if(bias_diff_off < -30) {
            this->bias_diff_off = -30;
        } else if(bias_diff_off > 200) {
            this->bias_diff_off = 200;
        } else {
            this->bias_diff_off = bias_diff_off;
        }

        if(bias_diff_on < -40) {
            this->bias_diff_on = -40;
        } else if(bias_diff_on > 60) {
            this->bias_diff_on = 60;
        } else {
            this->bias_diff_on = bias_diff_on;
        }

        if(bias_fo < -20) {
            this->bias_fo = -20;
        } else if(bias_fo > 0) {
            this->bias_fo = 0;
        } else {
            this->bias_fo = bias_fo;
        }

        if(bias_hpf < 0) {
            this->bias_hpf = 0;
        } else if(bias_hpf > 100) {
            this->bias_hpf = 100;
        } else {
            this->bias_hpf = bias_hpf;
        }

        if(bias_refr < -20) {
            this->bias_refr = -20;
        } else if(bias_refr > 200) {
            this->bias_refr = 200;
        } else {
            this->bias_refr = bias_refr;
        }

        return true;
    }
};

struct TrailFilter {
    bool enable;
    int threshold;
    std::string type;

    bool setParams(bool enable, int threshold, const std::string type) {
        this->enable = enable;
        this->threshold = threshold;
        if (type.compare("STC_CUT_TRAIL") == 0)
        {
            this->type = "STC_CUT_TRAIL";
        }
        else if (type.compare("STC_KEEP_TRAIL") == 0)
        {
            this->type = "STC_KEEP_TRAIL";
        }
        else if (type.compare("TRAIL") == 0)
        {
            this->type = "TRAIL";
        }
        else
        {
            return false;
        }

        return true;
    }
};

struct ERC {
    bool enable;
    int rate;

    bool setParams(bool enable, int rate) {
        this->enable = enable;
        if(rate > 150'000'000) {
            this->rate = 150'000'000;
        } else {
            this->rate = rate;
        }

        return true;
    }
};

struct CameraSettings {
    Biases biases;
    TrailFilter trail_filter;
    ERC erc;
};