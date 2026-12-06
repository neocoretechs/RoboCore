package com.neocoretechs.robocore.test;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Stack;

import org.jsoup.Jsoup;
import org.jsoup.nodes.Document;
import org.jsoup.nodes.Element;
import org.jsoup.select.Elements;

import com.neocoretechs.robocore.machine.bridge.CircularBlockingDeque;

public class ParseTest {
	static Stack<String> stack = new Stack<String>();
	static ArrayList<String> visited = new ArrayList<String>();
	public static boolean queueResults = false;
	public static CircularBlockingDeque<String> resultQueue = new CircularBlockingDeque<String>(512000);
	
	private static String parseFile(File f, String xPath) throws Exception {
		Document doc = Jsoup.parse(f, "UTF-8", f.toURI().toString());
		Elements results = null;
		results = doc.selectXpath(xPath);
		StringBuilder sb = new StringBuilder();
		for (Element e : results) {
		    String t = e.text().trim();
		    if (!t.isEmpty()) {
		        sb.append(t).append("\n");
		    }
		}
		return sb.toString();
	}
	private static String parseUrl(String urlc, String xPath) throws Exception {
		Document doc = Jsoup.connect(urlc)
				.userAgent("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/91.0.4472.124 Safari/537.36")
				.get();
		Elements results = null;
		results = doc.selectXpath(xPath);
		StringBuilder sb = new StringBuilder();
		for (Element e : results) {
		    String t = e.text().trim();
		    if (!t.isEmpty()) {
		        sb.append(t).append("\n");
		    }
		}
		return sb.toString();
	}
	public static void parseLinks(File f) throws IOException {
		Document doc = Jsoup.parse(f, "UTF-8", f.toURI().toString());
		Elements links = doc.select("a[href]");
		for (Element link : links) {
		    String abs = link.attr("abs:href");
		    if (abs == null || abs.isEmpty()) continue;
		    // Only follow HTML pages
		    if (abs.contains("?") || !abs.endsWith(".html")) continue;
		    // Avoid reprocessing
		    if(!visited.contains(abs)) {
		    	visited.add(abs);
		        stack.push(abs);
		    }
		}
	}
	public static void parseLinks(String urlc) throws IOException {
		Document doc = Jsoup.connect(urlc)
				.userAgent("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/91.0.4472.124 Safari/537.36")
				.get();
		Elements links = doc.select("a[href]");
		for (Element link : links) {
		    String abs = link.attr("abs:href");
		    if (abs == null || abs.isEmpty()) continue;
		    // Only follow HTML pages
		    if (abs.contains("?") || !abs.endsWith(".html")) continue;
		    // Avoid reprocessing
		    if(!visited.contains(abs)) {
		    	visited.add(abs);
		        stack.push(abs);
		    }
		}
	}
	public static void extractContent() throws Exception {
		while (!stack.isEmpty()) {
		    String file = stack.pop();
		    //System.out.println(">>> parsing file from link: " + file);
		    String fileTrim;
		    if (file.startsWith("file:/"))
		        fileTrim = file.substring(6);
		    else
		        fileTrim = file;

		    File f = new File(fileTrim);

		    // Extract real content
		    String desc = parseFile(f, "//div[@class='description']//div[@class='block']");
		    String methods = parseFile(f, "//table[contains(@class,'memberSummary')]//td[@class='colLast']");
		    String details = parseFile(f, "//div[@class='details']//div[contains(@class,'block')]");

		    if(desc != null && desc.trim().length() > 0) {
		    	//System.out.println("DESCRIPTION in file "+file+":\n" + desc);
			    if(queueResults)
			    	resultQueue.addLast("DESCRIPTION in file "+file+":\n" + desc);
		    }
		    if(methods != null && methods.trim().length() > 0) {
		    	//System.out.println("METHOD SUMMARY in file "+file+":\n" + methods);
			    if(queueResults)
			    	resultQueue.addLast("METHOD SUMMARY in file "+file+":\n" + methods);
		    }
		    if(details != null && details.trim().length() > 0) {
		    	//System.out.println("DETAILS in file "+file+":\n" + details);
			    if(queueResults)
			    	resultQueue.addLast("DETAILS in file "+file+":\n" + details);
		    }
		    // Continue traversal
		    parseLinks(f);
		}
	}
	public static void extractContentUrl() throws Exception {
		while (!stack.isEmpty()) {
		    String url = stack.pop();
		    //System.out.println(">>> parsing file from url: " + url);
		    // Extract real content
		    String desc = parseUrl(url, "//div[@class='description']//div[@class='block']");
		    String methods = parseUrl(url, "//table[contains(@class,'memberSummary')]//td[@class='colLast']");
		    String details = parseUrl(url, "//div[@class='details']//div[contains(@class,'block')]");

		    if(desc != null && desc.trim().length() > 0) {
		    	//System.out.println("DESCRIPTION in URL "+url+":\n" + desc);
			    if(queueResults)
			    	resultQueue.addLast("DESCRIPTION in URL "+url+":\n" + desc);
		    }
		    if(methods != null && methods.trim().length() > 0) {
		    	//System.out.println("METHOD SUMMARY in URL "+url+":\n" + methods);
			    if(queueResults)
			    	resultQueue.addLast("METHOD SUMMARY in URL "+url+":\n" + methods);
		    }
		    if(details != null && details.trim().length() > 0) {
		    	//System.out.println("DETAILS in URL "+url+":\n" + details);
			    if(queueResults)
			    	resultQueue.addLast("DETAILS in URL "+url+":\n" + details);
		    }
		    // Continue traversal
		    parseLinks(url);
		}
	}
	public static void extractStructure() throws Exception {
		while (!stack.isEmpty()) {
		    String file = stack.pop();
		    String fileTrim;
			//System.out.println(">>>parsing file from link:"+file);
			if(file.startsWith("file:/"))
				fileTrim = file.substring(6);
			else
				fileTrim = file;
			File f = new File(fileTrim);
		    String s = ParseTest.parseFile(f,"//a");
			if(s != null) {
				System.out.println(s);
			    if(queueResults) {
				    resultQueue.addLast(">>>parsing file from link:"+file);
			    	resultQueue.addLast(s);
			    }
			} //else
				//System.out.println("no text for "+f);
		}
	}
	public static void extractStructureUrl() throws Exception {
		while (!stack.isEmpty()) {
		    String url = stack.pop();
			//System.out.println(">>>parsing url from link:"+url);
		    String s = ParseTest.parseUrl(url,"//a");
			if(s != null) {
				System.out.println(s);
			    if(queueResults) {
			    	resultQueue.addLast(">>>parsing url from link:"+url);
			    	resultQueue.addLast(s);
			    }
			} //else
				//System.out.println("no text for "+url);
		}
	}
	public static void process(String arg) throws Exception {
		if(arg.startsWith("http")) {
			String f = arg;
			//System.out.println("parse url:"+f);
		    if(queueResults)
		    	resultQueue.addLast("parse url:"+f);
			String s = ParseTest.parseUrl(f,"//a");
			if(s != null) {
				//System.out.println(s);
			    if(queueResults)
			    	resultQueue.addLast(s);
			} //else
				//System.out.println("no text for "+f);
			parseLinks(f);
			extractStructureUrl();
			visited.clear();
			parseLinks(f);
			extractContentUrl();
		} else {
			// extract file content
			String file = arg;
			String fileTrim;
			if(file.startsWith("file://"))
				fileTrim = file.substring(7);
			else
				fileTrim = file;
			File f = new File(fileTrim);
			//System.out.println(">>>parsing file:"+fileTrim);
		    if(queueResults)
		    	resultQueue.addLast(">>>parsing file:"+fileTrim);
			String s = ParseTest.parseFile(f,"//a");
			if(s != null) {
				//System.out.println(s);
			    if(queueResults)
			    	resultQueue.addLast(s);
			} //else
				//System.out.println("no text for "+f);
			parseLinks(f);
			extractStructure();
			visited.clear();
			parseLinks(f);
			extractContent();
		}
	}
	
	public static void main(String[] args) throws Exception {
		queueResults = true;
		process(args[0]);
		String siz = "queue size="+resultQueue.size();
		while(!resultQueue.isEmpty()) {
			System.out.println(resultQueue.take());
		}
		System.out.println(siz);
	}
}
