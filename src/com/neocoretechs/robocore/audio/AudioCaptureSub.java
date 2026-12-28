package com.neocoretechs.robocore.audio;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.Map;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.atomic.AtomicInteger;

import org.ros.concurrent.CancellableLoop;
import org.ros.internal.loader.CommandLineLoader;
import org.ros.message.MessageListener;
import org.ros.namespace.GraphName;

import org.ros.node.AbstractNodeMain;
import org.ros.node.ConnectedNode;
import org.ros.node.DefaultNodeMainExecutor;
import org.ros.node.Node;
import org.ros.node.NodeConfiguration;
import org.ros.node.NodeListener;
import org.ros.node.NodeMainExecutor;
import org.ros.node.topic.Subscriber;

import com.neocoretechs.audio.ProcessAudioBytesInterface;
import com.neocoretechs.audio.StreamingPCMWriter;
import com.neocoretechs.audio.StreamingWavWriter;

import std_msgs.ByteMultiArray;

/**
 * This class presupposes that the mic is remote and streaming over the pcmcapture topic.
 * The {@link ProcessAudioBytesInterface} can be used to instantiate in place of {@link StreamingPCMWriter} or {@link StreamingWavWriter}
 * based on the Java Sound API
 * @author Jonathan Groff Copyright (C) NeoCoreTechs 2026
 */
public class AudioCaptureSub extends AbstractNodeMain implements ProcessAudioBytesInterface {
	private static boolean DEBUG = false;
	private static final String PCM_CAPTURE = "/pcmcapture";
	private volatile boolean isModelTalking = false;
	volatile boolean shouldRun = true;
	private final BlockingQueue<byte[]> queue = new LinkedBlockingQueue<>();
	float sampleRate;
	int channels;

	//private volatile boolean running = true;
	//private Thread inputThread;
	private final AtomicInteger sequenceNumber = new AtomicInteger(0);

	public AudioCaptureSub(NodeConfiguration cl, float sampleRate, int channels) {
		this.sampleRate = sampleRate;
		this.channels = channels;
		NodeMainExecutor nodeMainExecutor = DefaultNodeMainExecutor.newDefault();
		if(DEBUG)
			System.out.println(this.getClass().getName()+" constructor");
		nodeMainExecutor.execute(this, cl.getCommandLineLoader().build());
		if(DEBUG)
			System.out.println(this.getClass().getName()+" executing:"+this);
	}

	@Override
	public GraphName getDefaultNodeName() {
		return GraphName.of("pcmsub");
	}

	@Override
	public void onStart(final ConnectedNode connectedNode) {
		final Subscriber<std_msgs.ByteMultiArray> subspcm = connectedNode.newSubscriber(PCM_CAPTURE, ByteMultiArray._TYPE);
		
		connectedNode.addListener(new NodeListener() {
			@Override
			public void onError(Node node, Throwable throwable) {
				System.out.println("Error "+throwable+" on node:"+node);
				node.shutdown();
			}
			@Override
			public void onShutdown(Node node) {
			}
			@Override public void onShutdownComplete(Node node) {
				System.exit(1);
			}
			@Override public void onStart(ConnectedNode node) {
				System.out.println("Startup on node:"+node);
			}
		});
		if(DEBUG)
			System.out.println(this.getClass().getName()+" adding ByteMultiArray listener to:"+subspcm);
		
		subspcm.addMessageListener(
				new MessageListener<std_msgs.ByteMultiArray>() {
					@Override
					public void onNewMessage(std_msgs.ByteMultiArray msg) {
						if(!isModelTalking) {
							if(DEBUG)
								System.out.println(this.getClass().getName()+">>"+sequenceNumber.incrementAndGet() + ".) " + msg.getData());
							ByteBuffer llm = msg.getData();
							byte[] b = llm.array();
							try {
								writeBytes(b, 0, b.length);
							} catch (IOException e) {
								e.printStackTrace();
							}
						}
					}
				}
				);
		connectedNode.executeCancellableLoop(new CancellableLoop() {		
			@Override
			protected void setup() {
			}

			@Override
			protected void loop() throws InterruptedException {
			}
		});
	}

	@Override
	public void close() throws IOException {
	}

	@Override
	public void shouldRun(boolean runit) {
		shouldRun = runit;
	}

	@Override
	public int getChannels() {
		return channels;
	}

	@Override
	public float getSampleRate() {
		return sampleRate;
	}

	@Override
	public boolean shouldRun() {
		return shouldRun;
	}

	public void put(byte[] data) throws InterruptedException {
		queue.put(data);
	}
	@Override
	public byte[] take() throws InterruptedException {
		return queue.take();
	}

	@Override
	public void writeBytes(byte[] pcmBytes, int offset, int length) throws IOException {
		byte[] copy = new byte[length];
		System.arraycopy(  pcmBytes,  offset,  copy,  0,  length);
		try {
			queue.put(copy);
		} catch (InterruptedException e) {
			Thread.currentThread().interrupt();
		}
	}
	
	public void setModelTalking(boolean isTalking) {
		isModelTalking = isTalking;
	}
	public boolean modelTalking() {
		return isModelTalking;
	}
}
