#include <iostream>
#include <cmath>
#include "spindle_model.h"

int main() {
    int mismatches = 0;
    {
        float x[10] = { 1.043544f, 0.955062f, 1.237743f, 1.005911f, 1.151129f, 0.893552f, 0.976011f, 0.983372f, 1.101238f, 2.032868f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.19010f) > 1e-3f) {
            std::cerr << "Mismatch at test 0\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.636020f, 1.926572f, 10.389882f, 13.961701f, 6.351790f, 0.068062f, 1.240572f, 0.971602f, 1.017773f, 1.082870f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 52.27874f) > 1e-3f) {
            std::cerr << "Mismatch at test 1\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.941659f, 0.840143f, 1.045320f, 0.991083f, 1.143075f, 0.918211f, 0.946772f, 1.026428f, 1.017117f, 2.072384f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.23455f) > 1e-3f) {
            std::cerr << "Mismatch at test 2\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.221235f, 3.776734f, 1.063759f, 0.975162f, 0.254781f, 0.095043f, 1.082855f, 0.908071f, 0.984549f, 1.166492f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 1 || votes != 30 || fabsf(score - 19.60991f) > 1e-3f) {
            std::cerr << "Mismatch at test 3\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 1.117208f, 0.986363f, 1.168239f, 1.006006f, 1.086847f, 0.977969f, 1.134275f, 0.943380f, 0.901001f, 1.603606f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.14168f) > 1e-3f) {
            std::cerr << "Mismatch at test 4\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.908028f, 0.882444f, 0.961104f, 0.900592f, 0.999830f, 1.049692f, 0.935654f, 1.000417f, 1.081460f, 1.071610f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.10755f) > 1e-3f) {
            std::cerr << "Mismatch at test 5\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.709161f, 4.462580f, 0.776630f, 1.099441f, 0.209311f, 0.066997f, 0.987115f, 0.917072f, 0.936518f, 1.125177f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 1 || votes != 30 || fabsf(score - 23.97617f) > 1e-3f) {
            std::cerr << "Mismatch at test 6\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 5.778342f, 7.387136f, 0.948179f, 0.943483f, 0.128141f, 0.028953f, 0.978544f, 0.936843f, 1.070784f, 1.094035f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 1 || votes != 30 || fabsf(score - 42.65309f) > 1e-3f) {
            std::cerr << "Mismatch at test 7\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.245721f, 1.737708f, 9.027279f, 11.738592f, 6.043470f, 0.076261f, 1.117263f, 0.998255f, 1.142442f, 1.024746f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 44.82478f) > 1e-3f) {
            std::cerr << "Mismatch at test 8\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 2.924060f, 1.599618f, 7.680912f, 10.393696f, 5.734308f, 0.122348f, 1.148822f, 0.958852f, 1.015490f, 1.070684f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 39.02212f) > 1e-3f) {
            std::cerr << "Mismatch at test 9\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 1.003801f, 0.905969f, 1.090758f, 0.864428f, 1.015464f, 0.972412f, 1.021125f, 0.962870f, 0.957233f, 1.435175f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 0.72984f) > 1e-3f) {
            std::cerr << "Mismatch at test 10\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.383697f, 1.775136f, 8.543169f, 12.797094f, 5.969314f, 0.083583f, 1.198850f, 1.065045f, 0.960643f, 1.189322f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 45.80617f) > 1e-3f) {
            std::cerr << "Mismatch at test 11\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.570564f, 4.753246f, 1.008949f, 0.875127f, 0.196139f, 0.073104f, 0.968594f, 1.018632f, 0.988748f, 1.127152f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 1 || votes != 30 || fabsf(score - 24.66847f) > 1e-3f) {
            std::cerr << "Mismatch at test 12\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 2.634269f, 1.606571f, 6.327562f, 9.047838f, 4.846323f, 0.133845f, 1.104190f, 1.062255f, 1.268962f, 1.219710f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 32.46655f) > 1e-3f) {
            std::cerr << "Mismatch at test 13\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.928990f, 0.851589f, 0.936466f, 0.961492f, 1.052379f, 0.948709f, 0.962260f, 1.070446f, 1.116026f, 1.039140f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.17678f) > 1e-3f) {
            std::cerr << "Mismatch at test 14\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.288698f, 1.571625f, 9.476658f, 12.025060f, 6.750965f, 0.139649f, 1.092586f, 1.000515f, 0.979750f, 1.055551f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 47.24328f) > 1e-3f) {
            std::cerr << "Mismatch at test 15\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.996915f, 0.967566f, 1.016695f, 1.116552f, 1.043821f, 0.883028f, 0.999168f, 1.012624f, 1.075345f, 1.897160f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 0.76829f) > 1e-3f) {
            std::cerr << "Mismatch at test 16\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 1.000381f, 0.867355f, 1.212595f, 1.017054f, 1.210779f, 0.923942f, 1.027298f, 1.000112f, 0.990182f, 1.632650f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.28560f) > 1e-3f) {
            std::cerr << "Mismatch at test 17\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 2.918004f, 1.671560f, 7.371739f, 10.158267f, 5.232216f, 0.107735f, 1.129854f, 0.972479f, 0.975868f, 1.177909f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 37.29332f) > 1e-3f) {
            std::cerr << "Mismatch at test 18\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.842655f, 4.866894f, 1.042309f, 0.793491f, 0.189066f, 0.066235f, 0.973259f, 0.973319f, 0.893675f, 1.185382f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 1 || votes != 30 || fabsf(score - 26.01826f) > 1e-3f) {
            std::cerr << "Mismatch at test 19\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 1.016314f, 0.916842f, 1.092104f, 1.207933f, 1.239185f, 0.940077f, 1.019231f, 1.006366f, 0.978891f, 2.076872f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.19299f) > 1e-3f) {
            std::cerr << "Mismatch at test 20\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.973039f, 0.882192f, 0.977587f, 0.728070f, 0.910929f, 0.945710f, 0.981693f, 1.090073f, 1.062215f, 1.933044f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 30 || fabsf(score - 1.19711f) > 1e-3f) {
            std::cerr << "Mismatch at test 21\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 3.011637f, 1.698603f, 8.200640f, 10.249256f, 5.472500f, 0.083801f, 1.083124f, 1.262502f, 1.023414f, 1.177049f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 39.58959f) > 1e-3f) {
            std::cerr << "Mismatch at test 22\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 2.941867f, 1.643953f, 7.880770f, 9.966136f, 5.437726f, 0.090715f, 1.053590f, 1.022270f, 1.043083f, 1.071480f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 2 || votes != 30 || fabsf(score - 38.30629f) > 1e-3f) {
            std::cerr << "Mismatch at test 23\n";
            mismatches++;
        }
    }
    {
        float x[10] = { 0.920006f, 0.861155f, 1.015327f, 0.789335f, 0.985705f, 0.949839f, 0.931772f, 1.064094f, 1.155022f, 1.008752f };
        int votes = 0;
        int cls = SpindleML::predictRF(x, votes);
        float score = SpindleML::computeAnomalyScore(x);
        if (cls != 0 || votes != 29 || fabsf(score - 1.34566f) > 1e-3f) {
            std::cerr << "Mismatch at test 24\n";
            mismatches++;
        }
    }
    if (mismatches == 0) {
        std::cout << "PASS: All 25 C++ predictions match Python 100%!" << std::endl;
        return 0;
    }
    return 1;
}
