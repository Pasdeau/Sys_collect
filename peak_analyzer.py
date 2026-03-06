#!/usr/bin/env python3
"""
Peak and Baseline Noise Analyzer for EMI Detection
Automatically calculates peak-to-noise ratio to quantify EMI improvement
"""

import numpy as np
from collections import deque
from typing import Tuple, Optional

class PeakAnalyzer:
    """
    Analyzes signal to detect EMI peaks and calculate baseline noise.
    
    Metrics:
    - Baseline Noise: RMS of signal in quiet regions (no LED transitions)
    - Peak Amplitude: Maximum deviation from signal mean  
    - Peak-to-Noise Ratio: Peak / (2 × Baseline RMS)
    
    Good target: Ratio < 1.0 (peak within 2× baseline noise)
    """
    
    def __init__(self, window_size=2000, analysis_interval=5.0):
        """
        Args:
            window_size: Number of samples for rolling analysis
            analysis_interval: Print analysis every N seconds
        """
        self.window_size = window_size
        self.analysis_interval = analysis_interval
        
        # Rolling buffers for each LED phase
        self.phase_buffers = [deque(maxlen=window_size) for _ in range(5)]
        
        # Statistics tracking
        self.last_analysis_time = 0
        self.sample_count = 0
        
    def add_sample(self, phase: int, value: float, timestamp: float):
        """Add new sample to appropriate phase buffer"""
        if 0 <= phase <= 4:
            self.phase_buffers[phase].append(value)
            self.sample_count += 1
            
        # Periodic analysis
        if timestamp - self.last_analysis_time >= self.analysis_interval:
            self.print_analysis()
            self.last_analysis_time = timestamp
    
    def calculate_metrics(self, data: np.ndarray) -> Tuple[float, float, float]:
        """
        Calculate baseline noise, peak, and ratio.
        
        Returns:
            (baseline_rms, peak_amplitude, peak_to_noise_ratio)
        """
        if len(data) < 100:
            return (0.0, 0.0, 0.0)
        
        # Remove linear trend to focus on AC noise
        detrended = data - np.linspace(data[0], data[-1], len(data))
        
        # Baseline RMS (using central 80% to avoid edge effects)
        center_start = len(detrended) // 10
        center_end = len(detrended) * 9 // 10
        baseline_rms = np.std(detrended[center_start:center_end])
        
        # Peak amplitude (max absolute deviation)
        peak_amplitude = np.max(np.abs(detrended))
        
        # Peak-to-noise ratio
        ratio = peak_amplitude / (2.0 * baseline_rms) if baseline_rms > 0 else 0.0
        
        return (baseline_rms, peak_amplitude, ratio)
    
    def print_analysis(self):
        """Print comprehensive peak analysis for all phases"""
        if self.sample_count < 200:
            return
            
        print("\n" + "="*80)
        print(f"EMI PEAK ANALYSIS (samples: {self.sample_count})")
        print("="*80)
        
        phase_names = ["LED1", "LED2", "LED3", "LED4", "DARK"]
        overall_ratios = []
        
        for phase_idx, (name, buffer) in enumerate(zip(phase_names, self.phase_buffers)):
            if len(buffer) < 100:
                continue
                
            data = np.array(buffer)
            baseline, peak, ratio = self.calculate_metrics(data)
            
            # Status indicator
            if ratio < 1.0:
                status = "✓ EXCELLENT"
            elif ratio < 2.0:
                status = "○ GOOD"
            elif ratio < 3.0:
                status = "△ FAIR"
            else:
                status = "✗ POOR"
            
            print(f"{name:6s}: Noise={baseline:8.2f} uV  Peak={peak:8.2f} uV  "
                  f"Ratio={ratio:5.2f}  {status}")
            
            overall_ratios.append(ratio)
        
        if overall_ratios:
            avg_ratio = np.mean(overall_ratios)
            max_ratio = np.max(overall_ratios)
            
            print("-" * 80)
            print(f"Average Ratio: {avg_ratio:.2f}  |  Worst Phase: {max_ratio:.2f}")
            print()
            
            if max_ratio < 1.0:
                print("✓ RESULT: Peaks within 2× baseline noise - EXCELLENT EMI control")
            elif max_ratio < 2.0:
                print("○ RESULT: Low peaks detected - GOOD, minor EMI present")
            elif max_ratio < 3.0:
                print("△ RESULT: Moderate peaks - FAIR, consider further optimization")
            else:
                print("✗ RESULT: Significant peaks - POOR, EMI mitigation needed")
                print("   → Try: Lower TX power, adjust interval, or add filtering")
        
        print("="*80 + "\n")


def integrate_with_visualizer():
    """
    Usage example: How to integrate PeakAnalyzer with existing visualizer
    
    In ads1298_serial.py, modify Visualizer class:
    
    1. Import at top:
       from peak_analyzer import PeakAnalyzer
    
    2. In __init__:
       self.peak_analyzer = PeakAnalyzer(window_size=2000, analysis_interval=5.0)
       self.start_time = time.time()
    
    3. In append_frame, after voltage conversion:
       current_time = time.time() - self.start_time
       for phase_idx in range(5):
           if len(self.ch7_buckets[phase_idx]) > 0:
               # Get latest sample voltage
               latest_sample = vals[2]  # CH7 voltage
               self.peak_analyzer.add_sample(phase_idx, latest_sample * 1e6,  # Convert to uV
                                            current_time)
    """
    pass


if __name__ == "__main__":
    # Demo: Simulated test data
    print("Peak Analyzer Demo - Simulating EMI scenarios\n")
    
    analyzer = PeakAnalyzer(window_size=500, analysis_interval=1.0)
    
    # Scenario 1: Low noise (good)
    print("Scenario 1: Low EMI (TX power -8dBm, interval=7)")
    for i in range(500):
        phase = (i // 100) % 5
        baseline = np.random.normal(0, 10)  # 10uV baseline noise
        peak = 15 if i % 100 == 50 else 0   # Small 15uV peak
        analyzer.add_sample(phase, baseline + peak, i * 0.01)
    
    analyzer.print_analysis()
    
    # Scenario 2: High peaks (bad)
    print("\nScenario 2: High EMI (TX power 0dBm, interval=6)")
    analyzer2 = PeakAnalyzer(window_size=500, analysis_interval=1.0)
    for i in range(500):
        phase = (i // 100) % 5
        baseline = np.random.normal(0, 10)  # Same baseline
        peak = 80 if i % 100 == 50 else 0   # Large 80uV peak
        analyzer2.add_sample(phase, baseline + peak, i * 0.01)
    
    analyzer2.print_analysis()
