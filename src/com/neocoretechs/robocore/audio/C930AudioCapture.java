package com.neocoretechs.robocore.audio;

import java.io.IOException;

import javax.sound.sampled.*;

import com.neocoretechs.robocore.SynchronizedThreadManager;

public class C930AudioCapture implements Runnable {
    TargetDataLine line = null;
    ProcessAudioBytesInterface pabi = null;
    public void process(ProcessAudioBytesInterface pabi) throws Exception {
    	this.pabi = pabi;
        AudioFormat format = new AudioFormat(pabi.getSampleRate(), 16, pabi.getChannels(), true, false); // 48kHz, 16-bit, stereo, signed, little-endian
        DataLine.Info info = new DataLine.Info(TargetDataLine.class, format);
        for (Mixer.Info mixerInfo : AudioSystem.getMixerInfo()) {
            if (mixerInfo.getName().contains("C930e") || mixerInfo.getDescription().contains("C930e")) {
                Mixer mixer = AudioSystem.getMixer(mixerInfo);
                if (mixer.isLineSupported(info)) {
                    line = (TargetDataLine) mixer.getLine(info);
                    break;
                }
            }
        }
        if (line == null) {
        	
            throw new IllegalStateException("Logitech C930e audio capture line not found");
        }
        line.open(format, 8192); // 8KB internal ring buffer
		SynchronizedThreadManager.getInstance().init(new String[]{"AUDIOCAPTURE"});
		SynchronizedThreadManager.getInstance().spin(this,"AUDIOCAPTURE");
    }
    @Override
    public void run() {
        line.start();
        // Pre-allocate buffer for zero-allocation capture loop
        byte[] buffer = new byte[4096]; 
        while (pabi.shouldRun()) {
            int bytesRead = line.read(buffer, 0, buffer.length);
            if (bytesRead > 0) {
                try {
					pabi.writeBytes(buffer, 0, bytesRead);
				} catch (IOException e) {
					throw new RuntimeException(e);
				}
            }
        }  
    }
}



