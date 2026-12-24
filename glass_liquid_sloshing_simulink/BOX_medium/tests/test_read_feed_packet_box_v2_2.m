function tests = test_read_feed_packet_box_v2_2
tests = functiontests(localfunctions);
end

function setup(testCase)
folder=tempname;mkdir(folder);
testCase.TestData.folder=folder;
testCase.TestData.feed=fullfile(folder,'feed.dat');
testCase.TestData.flag=fullfile(folder,'feed.ok');
end

function teardown(testCase)
rmdir(testCase.TestData.folder,'s');
end

function testCompletePacket(testCase)
u=(1:30)';writePacket(testCase,u);
v=read_feed_packet_box_v2_2(testCase.TestData.feed,testCase.TestData.flag,1,0);
verifyEqual(testCase,v,u);verifyFalse(testCase,isfile(testCase.TestData.flag));
end

function testShortPacket(testCase)
writePacket(testCase,(1:16)');
verifyError(testCase,@()read_feed_packet_box_v2_2(testCase.TestData.feed,testCase.TestData.flag,1,0),'BOX_V2_2:Packet');
verifyTrue(testCase,isfile(testCase.TestData.flag));
end

function testStalePacket(testCase)
writePacket(testCase,(1:30)');
verifyError(testCase,@()read_feed_packet_box_v2_2(testCase.TestData.feed,testCase.TestData.flag,1,1),'BOX_V2_2:Packet');
end

function testFatalMarker(testCase)
writePacket(testCase,(1:30)');
fid=fopen([testCase.TestData.feed,'.error'],'w');fprintf(fid,'test fault');fclose(fid);
verifyError(testCase,@()read_feed_packet_box_v2_2(testCase.TestData.feed,testCase.TestData.flag,1,0),'BOX_V2_2:FluentFault');
end

function testTimeout(testCase)
verifyError(testCase,@()read_feed_packet_box_v2_2(testCase.TestData.feed,testCase.TestData.flag,.03,0),'BOX_V2_2:Timeout');
end

function writePacket(testCase,u)
fid=fopen(testCase.TestData.feed,'w');fprintf(fid,'%.9e ',u);fprintf(fid,'\n');fclose(fid);
fid=fopen(testCase.TestData.flag,'w');fclose(fid);
end
