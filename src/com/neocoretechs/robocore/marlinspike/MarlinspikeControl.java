package com.neocoretechs.robocore.marlinspike;

import java.io.IOException;
import java.io.Serializable;
import java.util.Arrays;
import java.util.List;


/**
 * The realtime control endpoint.<p>
 * The 2 critical elements that must be provided to sustain the operations of this class are;
 * <pre>
 * 1.) An {@code AsynchDemuxer} asynchronous demuxxer that can process the messages coming from 
 * the Marlinspike realtime subsystem.
 * 2.) A {@code DataportInterface} source of data to be demuxxed.
 * </pre>
 * The data port also serves, when writable, to receive directives that initiate responses to be demuxxed.<p>
 * This class talks to the serial drivers that communicate with the attached USB SBC  
 * that runs the embedded code that manages the motor controller in the Marlinspike realtime subsystem.<p>
 * Alternatively, a MarlinspikeDataPort may substitute for an attached SBC. The MarlinspikeDataPort uses the
 * GPIO functions under Linux SBC and the header attached to the board serving the Ros node.<p>
 * @author Jonathan Groff Copyright (C) NeoCoreTechs 2017,2020
 */
public class MarlinspikeControl implements MarlinspikeControlInterface, Serializable {
	private static final long serialVersionUID = 1L;
	public static boolean DEBUG = false;
	//float yawIMURads; = twistInfo.imuTheta
	int yawTargetDegrees;
	int targetDistance;
	int targetTime; 
	float[] accelDeltas;
	int[] ranges;
	boolean init = true;
	transient Object mutex = new Object();
	transient AsynchDemuxer asynchDemuxer;

	/* Stop the robot if it hasn't received a movement command in this number of milliseconds */
	public static int AUTO_STOP_INTERVAL = 2000;
	long lastMotorCommand = AUTO_STOP_INTERVAL;
	/* The base and odometry frames */
	//String baseFrame = "/base_link";
	//String odomFrame = "/odom";
	
	protected static boolean moving = false; // is the base in motion?

	public MarlinspikeControl(AsynchDemuxer asynchDemuxer) { 
		this.asynchDemuxer = asynchDemuxer; 
	}
	
	public static synchronized void clearMarlinspikeSettings(AsynchDemuxer asynchDemuxer) {
		String statCommand1 = "M37"; // clear PWM
		asynchDemuxer.addWrite(statCommand1);
		statCommand1 = "M35"; // clear digital pins
		asynchDemuxer.addWrite(statCommand1);
		statCommand1 = "M36"; // clear analog pins
		asynchDemuxer.addWrite(statCommand1);
	}

	/**
	 * Multi channel device control
	 * @param deviceName The topicName as it appears in the configuration 
	 * @param deviceLevel the values to set the levels of the device, int array one entry per channel
	 * @throws IOException
	 */
	public synchronized <T> void setDeviceLevels(String deviceName, T item) throws IOException {
		//List<TypeSlotChannelEnable> tsceList = asynchDemuxer.getNameToTypeSlotChannel(deviceName);
		List<TypeSlotChannelEnable> tsceList = asynchDemuxer.getTopicToTypeSlotChannel(deviceName);
		// even though we may define multiple tsce per device, we will send multiple values to control for one G5 or other command, so just take first channel entry
		TypeSlotChannelEnable tsce = tsceList.get(0);
		if(DEBUG) 
			System.out.println(this.getClass().getName()+" Device:"+deviceName+" slot:"+tsce.getSlot()+" channel:"+tsce.channel+" Thread:"+Thread.currentThread().getName());
		//String affectorCommand = "G5 Z"+tsce.slot+" C"+tsce.channel+" P"+String.valueOf(deviceLevel);
		if(item instanceof int[]) {
			String act = tsce.genActivate((int[])item);
			if(act != null)
				asynchDemuxer.addWrite(act);
			else
				throw new IOException("bad activation");
		} else {
				if(item instanceof Integer[]) {
					Integer[] it = (Integer[])item;
					int[] primitive = new int[it.length];
					for (int i = 0; i < it.length; i++) {
					    primitive[i] = it[i];
					}
					String act = tsce.genActivate(primitive);
					if(act != null)
						asynchDemuxer.addWrite(act);
					else
						throw new IOException("bad activation");
				} else {
					if(item instanceof Integer) {
						Integer it = (Integer)item;
						int[] primitive = new int[1];
						primitive[0] = it;
						String act = tsce.genActivate(primitive);
						if(act != null)
							asynchDemuxer.addWrite(act);
						else
							throw new IOException("bad activation");
					} else
						throw new IOException("unsupported type:"+item.getClass());
				}
		}
	}

	/**
	 * Generate a series of requests to query the Marlinspike realtime subsystem and retrieve status
	 * reports via various M codes issued to the realtime processing loop.<p>
	 * We issue the commands directly through the serial USB or other port or call the standalone method 
	 * and wait for status messages to be returned from the Marlinspike.<p>
	 * These reports are delineated by XML type headers and have various levels of structure, so a handler
	 * is used in a separate thread for each 'topic' that corresponds to a header from the status payload from the Marlinspike.<p>
	 * These processing threads get the asynchronously returned data by demultiplexing them from a circular blocking queue
	 * populated by the main run method of (@code AsynchDemuxer} which reads from the Marlinspike using the third party
	 * open source serial library and its own read and write threads, or processes the return from the MarlinspikeDataPort.<p>
	 * Once each handler has demuxxed the data from the queue, it creates a series of {@code MachineReading} instances which
	 * serve to order and give further structure to the retrieved data.<p>
	 * Each topic handler has it own queue of MachineReading instances and so in this way the realtime data which may come back
	 * in all sorts of order and at various times is categorized and ordered.<p>
	 * The other purpose of the MachineReading and the {@code MachineBridge} arbiter that mitigates the intermediate MachineReading
	 * processing is XML formatting using JAXB and suppling a JQuery ready set of XML compliant structures for web facing
	 * applications.
	 */
	public synchronized String reportAllControllerStatus() throws IOException {
		//getSystemStatus();
		//getAssignedPins();
		//getDigitalPinSetting();
		//getAnalogPinSetting();
		//getUltrasonicPinSetting();
		//getPWMPinSetting();
		//getMotorControlSetting();
		getControllerStatus();
		//getPWMControlSetting();
		if(DEBUG)
			System.out.println(this.getClass().getName()+".reportAllControllerStatus");
		return "Ok";
	}
	/** 
    * Report methods. The sequence is to issue the M-code to the MarlinSpike. The returned data will
    * include the proper <headers> which are 'demuxxed' and the correct MachineReadings are created from
    * the retrieved data and added to the queues in each MachineBridge instance for that topic
    * as they are retrieved from the MarlinSpike.<br/>
    * After issuing each M-code, call one of these methods to acquire the queue with the MachineReadings 
    * and call toString on them to build the proper output buffer for each topic, then do whatever with the String
    * payload.
    */
	public synchronized String reportSystemId() throws IOException {
		String statCommand1 = "M115"; // system id
		asynchDemuxer.addWrite(statCommand1);
		return "Ok";
	}
    /**
     * M700
     */
    public synchronized void getSystemStatus() throws IOException {
		String statCommand1 = "M700"; // report status
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M701
     */
    public synchronized void getDigitalPinSetting() throws IOException {
		String statCommand1 = "M701"; // report status
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M702
     */
    public synchronized void getAnalogPinSetting() throws IOException {
		String statCommand1 = "M702"; // report status
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M703
     */
    public synchronized void getUltrasonicPinSetting() throws IOException {
		String statCommand1 = "M703"; // report status
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M704
     */
    public synchronized void getPWMPinSetting() throws IOException {
		String statCommand1 = "M704"; // report status
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M706
     * @throws IOException 
     */
    public synchronized void getAssignedPins() throws IOException {
		String statCommand1 = "M706"; // report all pins in use
		asynchDemuxer.addWrite(statCommand1);	
    }
    /**
     * M705
     * @throws IOException 
     */
    public synchronized void getMotorControlSetting() throws IOException {
		String statCommand1 = "M705"; // report all pins in use
		asynchDemuxer.addWrite(statCommand1);
    }
    /**
     * M798 [Z<slot> X]
     * @throws IOException 
     */
    public synchronized void getPWMControlSetting() throws IOException {
    	for(int i = 0; i < 10; i++) {
    		String statCommand1 = "M798 Z"+i+" X"; // report all pins in use
    		asynchDemuxer.addWrite(statCommand1);
    	}
    }
    /**
     * M999 Reset MCU
     * @throws IOException 
     */
    public synchronized int commandReset() throws IOException {
    	return 0;
    }

    /**
     * M798 [Z&lt;slot&gt;]
     * @return A String payload of the status of each of the assigned motor controllers.
     * @throws IOException 
     */
    public synchronized void getControllerStatus() throws IOException {
			if(DEBUG)
				System.out.println(this.getClass().getName()+".reportAllControllerSatus");
    		String statCommand1 = "M798"; // report all pins in use
    		asynchDemuxer.addWrite(statCommand1);
    }
	@Override
	public void commandStop() throws IOException {
		String motorCommand1 = "M81";
		asynchDemuxer.addWrite(motorCommand1);	
	}

}

