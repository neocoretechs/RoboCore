package com.neocoretechs.robocore.audio;

import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;

import javax.speech.AudioException;
import javax.speech.EngineException;

import org.json.JSONObject;
import org.ros.concurrent.CancellableLoop;
import org.ros.message.MessageListener;
import org.ros.namespace.GraphName;
import org.ros.node.AbstractNodeMain;
import org.ros.node.ConnectedNode;
import org.ros.node.Node;
import org.ros.node.NodeConfiguration;
import org.ros.node.topic.Publisher;
import org.ros.node.topic.Subscriber;
import org.vosk.Model;
import org.vosk.Recognizer;

import com.neocoretechs.audio.ProcessAudioBytesInterface;
import com.neocoretechs.audio.StreamingPCMWriter;
import com.neocoretechs.audio.StreamingWavWriter;
import com.neocoretechs.talker.VoxHumana;

import std_msgs.ByteMultiArray;

import org.ros.node.NodeListener;
/**
 * Employ the Vosk speech recognizer and VoxHumana speech synthesizer to communicate with remote LLM node.
 * This class presupposes that the mic is remote and streaming over the pcmcapture topic. speakers are on the same node.
 * The {@link ProcessAudioBytesInterface} can be used to instantiate in {@link StreamingPCMWriter} or {@link StreamingWavWriter}
 * based on the Java Sound API. The VoxHumana JAR contains the necessary Vosk classes leaving only the
 * Vosk model which must be loaded from a remote source. In the case the __model command line remapping 
 * supplies the location of the model.
 * @see AudioCaptureSub
 * @see AudioCapturePub
 * @author Jonathan Groff Copyright (C) NeoCoreTechs 2026
 */
public class ChatTalkerSubs extends AbstractNodeMain {
	private static boolean DEBUG = false;
	private static boolean DISPLAY = false;
	private Model model;
	private ProcessAudioBytesInterface writer;
	private Recognizer recognizer;
	private VoxHumana vox = VoxHumana.getInstance();
    private static final String USER_PROMPT = "/user_prompt";
    private static final String LLM = "/model";
   
    private String modelName;
    private NodeConfiguration cl;
	private Set<String> junk = Set.of(
		    "the",
		    "a",
		    "an",
		    "uh",
		    "um"
		);
	private volatile boolean isModelTalking = false;

    //private volatile boolean running = true;
    //private Thread inputThread;
    private final AtomicInteger sequenceNumber = new AtomicInteger(0);
    
    @Override
    public GraphName getDefaultNodeName() {
        return GraphName.of("chattest");
    }

    @Override
    public void onStart(final ConnectedNode connectedNode) {
        final Publisher<std_msgs.String> chatpub = connectedNode.newPublisher(USER_PROMPT, std_msgs.String._TYPE);
        final Subscriber<std_msgs.String> subschat = connectedNode.newSubscriber(LLM, std_msgs.String._TYPE);
		Map<String, String> remaps = connectedNode.getNodeConfiguration().getCommandLineLoader().getSpecialRemappings();
		cl = connectedNode.getNodeConfiguration();

		if(remaps.containsKey("__model") ) {
			modelName = remaps.get("__model");
		} else {
			throw new RuntimeException("Must specify __model:=<name> to configure parameters.");
		}
		if(DEBUG)
			System.out.printf("Model name as %s%n",modelName);
        subschat.addMessageListener(
        		new MessageListener<std_msgs.String>() {
        			@Override
        			public void onNewMessage(std_msgs.String msg) {
        				System.out.println(sequenceNumber.get() + ".) " + msg.getData());
        				String llm = msg.getData();
        				if(DEBUG)
        					System.out.println("LLM response:"+llm);
        				int foreThought = llm.indexOf("</think>");
        				if(foreThought != -1)
        					llm = llm.substring(foreThought+8,llm.length());
        				try {
        					isModelTalking = true;
        					((AudioCaptureSub)writer).setModelTalking(true);
        					vox.doSpeak(llm);
          					((AudioCaptureSub)writer).setModelTalking(false);
        					isModelTalking = false;
        				} catch (EngineException | AudioException | IllegalArgumentException | InterruptedException e) {
        					e.printStackTrace();
        				}
        			}
        		}
        );
  
        connectedNode.addListener(new NodeListener() {
            @Override
            public void onError(Node node, Throwable throwable) {
            	System.out.println("Error "+throwable+" on node:"+node);
            	node.shutdown();
            }
            @Override
            public void onShutdown(Node node) {
             	System.out.println("Shutdown on node:"+node);
              	model.close();
            	recognizer.close();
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
    				model = new Model(modelName);
     				recognizer = new Recognizer(model, 16000);
    				//writer = new StreamingPCMWriter(16000, 1);//StreamingWavWriter(new File("testaudio.wav"),16000,1);//
     				writer = new AudioCaptureSub(cl, 16000.0f, 1);
    			} catch(Exception e) {
    				throw new RuntimeException(e);
    			}
    		}

    		@Override
    		protected void loop() throws InterruptedException {
    			int seq = sequenceNumber.incrementAndGet();
    			String recog;
				JSONObject j ;
    			while (writer.shouldRun()) {
    				byte[] audio = writer.take();
    				if(isModelTalking)
    					continue;
    				if (recognizer.acceptWaveForm(audio,audio.length)) {
    					recog = recognizer.getResult();
    					if(DEBUG)
    						System.out.println("result:"+recog);
    					j = new JSONObject(recog);
    					String out = j.optString("text", "");
    					if(DEBUG || DISPLAY)
    						System.out.println(seq+" >>"+out);
    					sendMessage(chatpub, out);
    				}
    			}
    			recog = recognizer.getFinalResult();
				if(DEBUG)
					System.out.println("final result:"+recog);
				j = new JSONObject(recog);
				String out = j.optString("text", "");
				if(DEBUG || DISPLAY)
					System.out.println(seq+" >>>"+out);
				sendMessage(chatpub, out);
    	}
    });
    }
    private void sendMessage(Publisher<std_msgs.String> chatpub, String line) {
		if(line != null && !line.isBlank() && !line.isEmpty()) {
			line = line.trim();
			if(junk.contains(line.toLowerCase()))
				    return;
			std_msgs.String sm = chatpub.newMessage();
			sm.setData(line);
			if(DEBUG)
				System.out.println("publishing to "+chatpub);
			chatpub.publish(sm);
		}
    }
}
