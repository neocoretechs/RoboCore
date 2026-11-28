package com.neocoretechs.robocore.config;

import java.util.Arrays;

/**
 * Defines a Stick axis. Upon configuration we have to set the position of the stick axis desired.
 * We do this through the constructor.
 * @author Jonathan Groff Copyright (C) NeoCoreTechs 2026
 */
public final class StickAxisRight implements AxisInterface<Integer[]> {
	private static final long serialVersionUID = 1L;
	private static final String type = "Axis";
	private static final String[] nameArray= {"StickAxisRight"};
	private int[] positionArray = {1,3};
	public StickAxisRight() {
	}
	@Override
	public String getType() {
		return type;
	}
	@Override
	public String[] getNameArray() {
		return nameArray;
	}
	@Override
	public int[] getPositionArray() {
		return positionArray;
	}
	@Override
	public void setPositionArray(int[] values) {
		positionArray = values;
	}
	@Override
	public Integer[] matches(float[] axes) {
		Integer[] res = new Integer[2];
		float x = axes[positionArray[0]];
		float y = axes[positionArray[1]];
		float mag = (float)Math.sqrt(x*x + y*y);
		if (mag < 0.08f) {
		    x = 0;
		    y = 0;
		}
		res[0] = -(int)(x*1000.0f);
		res[1] = -(int)(y*1000.0f);
		return res;
	}
	@Override
	public Integer[] matches(int[] buttons) {
		return new Integer[0];
	}
	@Override
	public boolean isAxis() {
		return true;
	}
	@Override
	public boolean isButton() {
		return false;
	}
	@Override
	public String toString() {
		return String.format("%s type=%s, nameArray=%s, positionArray=%s",this.getClass().getName(), type, Arrays.toString(nameArray), Arrays.toString(positionArray));
	}
}
