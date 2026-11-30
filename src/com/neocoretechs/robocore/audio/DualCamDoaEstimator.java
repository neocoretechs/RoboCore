package com.neocoretechs.robocore.audio;

public class DualCamDoaEstimator {
    private static final double SPEED_OF_SOUND = 343.0; // m/s at ~20°C
    private final int sampleRate;
    private final double baselineMeters;
    private final double maxLagSamples;
    
    // Pre-allocated buffers for radix-2 FFT (size must be power of 2, e.g., 1024)
    private final int n;
    private final double[] reA, imA, reB, imB, reCross, imCross;
    
    // Calibrated startup offset in fractional samples (adjust at boot for 0° center)
    private double clockOffsetSamples = 0.0;

    public DualCamDoaEstimator(int fftSize, int sampleRate, double baselineMeters) {
        this.n = fftSize;
        this.sampleRate = sampleRate;
        this.baselineMeters = baselineMeters;
        this.maxLagSamples = (baselineMeters / SPEED_OF_SOUND) * sampleRate;

        this.reA = new double[n];
        this.imA = new double[n];
        this.reB = new double[n];
        this.imB = new double[n];
        this.reCross = new double[n];
        this.imCross = new double[n];
    }

    public void setClockOffsetSamples(double offset) {
        this.clockOffsetSamples = offset;
    }

    /**
     * Computes Direction of Arrival in degrees (-90.0 to +90.0).
     * Returns Double.NaN if signal energy is below the silence threshold.
     */
    public double estimateAngleDegrees(short[] leftPcm, short[] rightPcm, double rmsThreshold) {
        double sumSq = 0.0;
        for (int i = 0; i < n; i++) {
            // Apply Hann window to reduce spectral leakage from indoor truncation
            double window = 0.5 * (1.0 - Math.cos((2.0 * Math.PI * i) / (n - 1)));
            double l = leftPcm[i] * window;
            double r = rightPcm[i] * window;
            sumSq += l * l;

            reA[i] = l;
            imA[i] = 0.0;
            reB[i] = r;
            imB[i] = 0.0;
        }

        // Voice/Sound Activity Gate: ignore quiet room noise
        if (Math.sqrt(sumSq / n) < rmsThreshold) {
            return Double.NaN;
        }

        fft(reA, imA, false);
        fft(reB, imB, false);

        // Cross-Power Spectrum with PHAT weighting: (A * conj(B)) / |A * conj(B)|
        for (int i = 0; i < n; i++) {
            double real = reA[i] * reB[i] + imA[i] * imB[i];
            double imag = imA[i] * reB[i] - reA[i] * imB[i];
            double mag = Math.hypot(real, imag) + 1e-12; // epsilon prevents div-by-zero
            reCross[i] = real / mag;
            imCross[i] = imag / mag;
        }

        // Inverse FFT gives generalized cross-correlation in time domain
        fft(reCross, imCross, true);

        // Search only within physically possible lag window (+- maxLagSamples + margin)
        int searchBound = (int) Math.ceil(maxLagSamples) + 5;
        int bestIdx = 0;
        double maxVal = -Double.MAX_VALUE;

        for (int lag = -searchBound; lag <= searchBound; lag++) {
            int idx = (lag + n) % n;
            if (reCross[idx] > maxVal) {
                maxVal = reCross[idx];
                bestIdx = lag;
            }
        }

        // Parabolic interpolation for sub-sample accuracy
        int idxPrev = (bestIdx - 1 + n) % n;
        int idxCurr = (bestIdx + n) % n;
        int idxNext = (bestIdx + 1 + n) % n;

        double y0 = reCross[idxPrev];
        double y1 = reCross[idxCurr];
        double y2 = reCross[idxNext];
        double denom = (y0 - 2.0 * y1 + y2);
        double delta = (Math.abs(denom) > 1e-12) ? 0.5 * (y0 - y2) / denom : 0.0;

        double exactLag = (bestIdx + delta) - clockOffsetSamples;

        // Clamp to physical [-1, 1] arcsin domain
        double sinTheta = Math.max(-1.0, Math.min(1.0, exactLag / maxLagSamples));
        return Math.toDegrees(Math.asin(sinTheta));
    }

    // Standard in-place Cooley-Tukey Radix-2 FFT
    private void fft(double[] re, double[] im, boolean inverse) {
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                double tmpRe = re[i]; re[i] = re[j]; re[j] = tmpRe;
                double tmpIm = im[i]; im[i] = im[j]; im[j] = tmpIm;
            }
        }
        for (int len = 2; len <= n; len <<= 1) {
            double ang = 2.0 * Math.PI / len * (inverse ? 1 : -1);
            double wLenRe = Math.cos(ang), wLenIm = Math.sin(ang);
            for (int i = 0; i < n; i += len) {
                double wRe = 1.0, wIm = 0.0;
                for (int j = 0; j < len / 2; j++) {
                    double uRe = re[i + j], uIm = im[i + j];
                    double vRe = re[i + j + len / 2] * wRe - im[i + j + len / 2] * wIm;
                    double vIm = re[i + j + len / 2] * wIm + im[i + j + len / 2] * wRe;
                    re[i + j] = uRe + vRe;
                    im[i + j] = uIm + vIm;
                    re[i + j + len / 2] = uRe - vRe;
                    im[i + j + len / 2] = uIm - vIm;
                    double nextWRe = wRe * wLenRe - wIm * wLenIm;
                    wIm = wRe * wLenIm + wIm * wLenRe;
                    wRe = nextWRe;
                }
            }
        }
        if (inverse) {
            for (int i = 0; i < n; i++) {
                re[i] /= n;
                im[i] /= n;
            }
        }
    }
}

