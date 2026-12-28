package com.neocoretechs.robocore.audio;

import java.beans.PropertyVetoException;
import java.io.IOException;

import java.util.Map;
import java.util.Set;
import java.util.concurrent.BlockingQueue;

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
import com.neocoretechs.audio.SynchronizedThreadManager;
import com.neocoretechs.robocore.machine.bridge.CircularBlockingDeque;
import com.neocoretechs.talker.VoxHumana;
import com.neocoretechs.talker.VoxHumana.percentVals;

import trajectory_msgs.ComeToHeadingStamped;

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
	private static boolean DEBUG = true;
	private static boolean DISPLAY = false;
	private Model model;
	private ProcessAudioBytesInterface writer;
	private Recognizer recognizer;
	private VoxHumana vox = VoxHumana.getInstance();
    private static final String USER_PROMPT = "/user_prompt";
    private static final String LLM = "/model";
	private VoxTalk voxtalk = null;
    private String modelName;
    private NodeConfiguration cl;
	private Set<String> junk = Set.of(
		    "the",
		    "a",
		    "an",
		    "uh",
		    "is",
		    "um"
		);
	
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
    	final Publisher<trajectory_msgs.ComeToHeadingStamped> subsmodelmove = connectedNode.newPublisher("/model_commands/move", ComeToHeadingStamped._TYPE);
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
    					if(DEBUG)
    						System.out.println("LLM response "+sequenceNumber.get() + ".) " + msg.getData());
    					String llm = msg.getData();
    					if(voxtalk != null)
    						voxtalk.addQueue(llm);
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
    			if(model != null)
    				model.close();
    			if(recognizer != null)
    				recognizer.close();
    			try {
    				if(writer != null)
    					writer.close();
    			} catch (IOException e) {}
    			if(voxtalk != null)
    				voxtalk.close();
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
    				voxtalk = new VoxTalk(vox, (AudioCaptureSub) writer);
    				SynchronizedThreadManager.getInstance().init(new String[]{"VOXTALKER"});
    				SynchronizedThreadManager.getInstance().spin(voxtalk,"VOXTALKER");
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
    				if(((AudioCaptureSub)writer).modelTalking())
    					continue;
    				if (recognizer.acceptWaveForm(audio,audio.length)) {
    					recog = recognizer.getResult();
    					if(DEBUG)
    						System.out.println("result:"+recog);
    					j = new JSONObject(recog);
    					String out = j.optString("text", "");
    					if(DEBUG || DISPLAY)
    						System.out.println(seq+" >>"+out);
    					// process potential localized commands here, dont send them on to model.
    					if(!processCommand(out))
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
				if(!processCommand(out))
					sendMessage(chatpub, out);
    		}
    	});
    }

    /**
     * Process potential command locally, not to be forwarded to model
     * @param command potential command
     * @return true if command encountered 
     */
    private boolean processCommand(String command) {
      	if(command != null && !command.isBlank() && !command.isEmpty()) {
    		command = command.trim();
    		if(junk.equals(command.toLowerCase()))
    			return false;
    	} else
    		return false;
    	if(command.startsWith("volume up") || command.startsWith("volume down")) {
    		try {
    			float vol = vox.getVolume();
    			float volNew = vox.setVolume(command);
    			if(vol == volNew)
    				System.out.println("<<< Volume was unchanged despite directive! >>>");
    			else
    				System.out.println("<<< Volume changed to "+volNew+" >>>");
    			return true;
    		} catch (PropertyVetoException e) {
    			System.out.println("<< Volume unchanged due to exception "+e+" >>>");
    			return true;
    		}
    	} else {
    		if(command.equals("engage follow")) {
    			return true;
    		} else {
    			if(command.equals("disengage follow")) {
    				return true;
    			} else {
    				if(command.equals("stop")) {
    					return true;
    				} else {
    					if(command.startsWith("forward") || command.startsWith("backward")) {
    						processMoveDirective(command);
    						return true;
    					}
    				}
    			}
    		}
    	}
    	return false;
    }
    /**
     * 
     * @param command
     */
    private void processMoveDirective(String command) {
    	String[] pc = command.split(" ");
    	if(pc[0].equals("forward")) {
    		if(pc.length > 1) {
    			switch(pc[1]) {
    			case "left": // forward left X degrees Y percent
    				if(pc.length > 4) {
    					try { // forward left X degrees Y (percent)
    						percentVals pctd = percentVals.valueOf(pc[2]);
    						if(pc[3].equals("degrees")) {
    							try { // forward left X degrees Y (percent)
    								percentVals pctp = percentVals.valueOf(pc[4]);
    							} catch(IllegalArgumentException iae) {
    								break;
    							}
    						}
    					} catch(IllegalArgumentException iae) {
    						break;
    					}
    				}
    				break;
    			case "right": // forward right X degrees Y percent
    				if(pc.length > 4) {
    					try { // forward right X  degrees Y (percent)
    						percentVals pctd = percentVals.valueOf(pc[2]);
    						if(pc[3].equals("degrees")) {
    							try { // forward right X degrees Y (percent)
    								percentVals pctp = percentVals.valueOf(pc[4]);
    							} catch(IllegalArgumentException iae) {
    								break;
    							}
    						}
    					} catch(IllegalArgumentException iae) {
    						break;
    					}
    				}
    				break;
    			default:
    				try { // forward X (percent)
    					percentVals pctv = percentVals.valueOf(pc[1]);
    				} catch(IllegalArgumentException iae) {
    					break;
    				}
    			}
    		}
    	} else {
    		if(pc[0].equals("back") || pc[0].equals("backward")) {
    			if(pc.length > 1) {
    				switch(pc[1]) {
    				case "left": // back left X degrees Y percent
    					if(pc.length > 4) {
    						try { // back left X degrees Y (percent)
    							percentVals pctd = percentVals.valueOf(pc[2]);
    							if(pc[3].equals("degrees")) {
    								try { // back left X degrees Y (percent)
    									percentVals pctp = percentVals.valueOf(pc[4]);
    								} catch(IllegalArgumentException iae) {
    									break;
    								}
    							}
    						} catch(IllegalArgumentException iae) {
    							break;
    						}
    					}
    					break;
    				case "right": // back right X degrees Y percent
    					if(pc.length > 4) {
    						try { // back right X degrees Y (percent)
    							percentVals pctd = percentVals.valueOf(pc[2]);
    							if(pc[3].equals("degrees")) {
    								try { // back right X degrees Y (percent)
    									percentVals pctp = percentVals.valueOf(pc[4]);
    								} catch(IllegalArgumentException iae) {
    									break;
    								}
    							}
    						} catch(IllegalArgumentException iae) {
    							break;
    						}
    					}
    					break;
    				default:
    					try { // back X (percent)
    						percentVals pctv = percentVals.valueOf(pc[1]);
    					} catch(IllegalArgumentException iae) {
    						break;
    					}
    				}
    			}
    		} else {
    			if(pc[0].equals("pivot")) {
    				if(pc.length > 1) {
    					switch(pc[1]) {
    					case "left": // pivot left X percent
    						if(pc.length > 3) {
    							try { // pivot left X (percent)
    								percentVals pctp = percentVals.valueOf(pc[2]);
    							} catch(IllegalArgumentException iae) {
    								break;
    							}
    						}
    						break;
    					case "right": // pivot right X percent
    						if(pc.length > 3) {
    							try { // pivot right X (percent)
    								percentVals pctp = percentVals.valueOf(pc[2]);
    							} catch(IllegalArgumentException iae) {
    								break;
    							}
    						}
    						break;
    					default:
    						break;
    					}
    				}
    			}
    		}
    	}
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

    static final class VoxTalk implements Runnable {
    	private final CircularBlockingDeque<String> queue = new CircularBlockingDeque<>(16);
    	private volatile boolean shouldRun = true;
    	private VoxHumana vox;
    	private AudioCaptureSub writer;
    	public VoxTalk(VoxHumana vox, AudioCaptureSub writer) {
    		this.vox = vox;
    		this.writer = writer;
    	}
    	@Override
    	public void run() {
    		while(shouldRun) {
    			try {
    				String llm = queue.take();
    				((AudioCaptureSub)writer).setModelTalking(true);
    				int foreThought = llm.indexOf("</think>");
    				if(foreThought != -1)
    					llm = llm.substring(foreThought+8,llm.length());
    				vox.doSpeak(llm);
    				((AudioCaptureSub)writer).setModelTalking(false);
    			} catch (InterruptedException ie) { 
    				shouldRun = false;
    				System.out.println("vox processing thread interrupted, exiting...");
    			} catch(EngineException | AudioException | IllegalArgumentException e) {
    				System.out.println("vox processing thread encountered an exception..."+e);
      				e.printStackTrace();
    			}
    		}	
    	}
    	public void addQueue(String text) {
    		queue.addLast(text);
    	}
    	public void close() {
    		Thread.currentThread().interrupt();
    	}
    }
}
