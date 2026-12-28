package com.neocoretechs.robocore.audio;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

import org.ros.concurrent.CancellableLoop;
import org.ros.namespace.GraphName;
import org.ros.node.AbstractNodeMain;
import org.ros.node.ConnectedNode;
import org.ros.node.Node;
import org.ros.node.topic.Publisher;

import com.neocoretechs.audio.ProcessAudioBytesInterface;
import com.neocoretechs.audio.StreamingPCMWriter;
import com.neocoretechs.audio.StreamingWavWriter;

import std_msgs.ByteMultiArray;

import org.ros.node.NodeListener;
/**
 * The {@link ProcessAudioBytesInterface} can be used to instantiate in {@link StreamingPCMWriter} or {@link StreamingWavWriter}
 * based on the Java Sound API. The capture is streamed over the pcmcapture topic
 * @see AudioCaptureSub
 * @author Jonathan Groff Copyright (C) NeoCoreTechs 2026
 */
public class AudioCapturePub extends AbstractNodeMain {
	private static boolean DEBUG = false;
	private ProcessAudioBytesInterface writer;
    private static final String PCM_CAPTURE = "/pcmcapture";
    public String captureDevice = "Jack Mic (Realtek(R) Audio)";
    private static long onTime;
    private double threshold = 100.0;

    //private volatile boolean running = true;
    //private Thread inputThread;
    private final AtomicInteger sequenceNumber = new AtomicInteger(0);
    
    @Override
    public GraphName getDefaultNodeName() {
        return GraphName.of("pcmpub");
    }

    @Override
    public void onStart(final ConnectedNode connectedNode) {
        final Publisher<std_msgs.ByteMultiArray> pcmpub = connectedNode.newPublisher(PCM_CAPTURE, ByteMultiArray._TYPE);
		Map<String, String> remaps = connectedNode.getNodeConfiguration().getCommandLineLoader().getSpecialRemappings();
    	if(remaps.containsKey("__capture") ) {
			captureDevice = remaps.get("__capture");
			System.out.println("Capture device set to:"+captureDevice);
		} else {
			System.out.println("Capture device set to default:"+captureDevice);
		}
      	if(remaps.containsKey("__threshold") ) {
    		String dt = remaps.get("__threshold");
    		threshold = Double.parseDouble(dt);
    		System.out.println("Threshold set to:"+threshold);
    	} else {
    		System.out.println("Threshold set to default:"+threshold);
    	}
        connectedNode.addListener(new NodeListener() {
            @Override
            public void onError(Node node, Throwable throwable) {
            	System.out.println("Error "+throwable+" on node:"+node);
            	node.shutdown();
            }
            @Override
            public void onShutdown(Node node) {
             	System.out.println("Shutdown on node:"+node);
              	try {
					writer.close();
				} catch (IOException e) {}
            }
            @Override public void onShutdownComplete(Node node) {
               	System.exit(1);
            }
            @Override public void onStart(ConnectedNode node) {
            	System.out.println("Startup on node:"+node);
            }
        });
        
    	connectedNode.executeCancellableLoop(new CancellableLoop() {		
    		@Override
    		protected void setup() {
    			try {
    				writer = new StreamingPCMWriter(16000, 1, captureDevice);//StreamingWavWriter(new File("testaudio.wav"),16000,1);//
    			} catch(Exception e) {
    				throw new RuntimeException(e);
    			}
    		}

    		@Override
    		protected void loop() throws InterruptedException {
    			while (writer.shouldRun()) {
    				byte[] audio = writer.take();
    				if(hasSignal(audio, audio.length, threshold)) {
    					int seq = sequenceNumber.incrementAndGet();
    					if(DEBUG)
    						System.out.println(seq+".) "+audio.length);
    					ByteMultiArray bma = pcmpub.newMessage();
    					bma.setData(ByteBuffer.wrap(audio));
    					pcmpub.publish(bma);
    				}
    			}
    		}
    });
    }
    /**
     * RMS gate
     * @param pcm bytes from capture
     * @param bytesRead number read
     * @param threshold gate threshold
     * @return true if sample good to go
     */
    private static boolean hasSignal(byte[] pcm, int bytesRead, double threshold) {
    	if(System.currentTimeMillis() - onTime < 5000)
    		return true;
        long sum = 0;
        int samples = bytesRead / 2;
        for (int i = 0; i < bytesRead; i += 2) {
            short sample = (short)(((pcm[i + 1] & 0xFF) << 8)
                                 |  (pcm[i] & 0xFF));
            sum += (long)sample * sample;
        }
        double rms = Math.sqrt((double)sum / samples);
        boolean gateOff = rms >= threshold;
        if(gateOff)
        	onTime = System.currentTimeMillis();
        return gateOff;
    }
}
