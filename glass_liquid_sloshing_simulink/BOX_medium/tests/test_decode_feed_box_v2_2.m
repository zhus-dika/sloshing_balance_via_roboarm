function tests = test_decode_feed_box_v2_2
tests = functiontests(localfunctions);
end

function testLiquidOnly(testCase)
u = packet();
[m,c,I,Ip,cLiquid,F,M,valid] = decode_feed_box_v2_2(u);
verifyEqual(testCase,m,u(2));
verifyEqual(testCase,c,cLiquid,'AbsTol',1e-12);
verifyEqual(testCase,I,[u(7),u(10),u(12);u(10),u(8),u(11);u(12),u(11),u(9)]);
verifyEqual(testCase,Ip,[u(11);u(12);u(10)]);
verifyEqual(testCase,F,u(23:25));
verifyEqual(testCase,M,u(26:28));
verifyTrue(testCase,valid);
end

function testCombinedShell(testCase)
u = packet();u(2)=u(3)+0.035;
[~,c,~,~,cLiquid] = decode_feed_box_v2_2(u,0.035,[0;0;0.05]);
verifyEqual(testCase,c,(u(3)*cLiquid+0.035*[0;0;0.05])/u(2),'AbsTol',1e-12);
verifyGreaterThan(testCase,c(3),cLiquid(3));
end

function testInvalidLoads(testCase)
u=packet();u(17:30)=0;
[~,~,~,~,~,F,M,valid]=decode_feed_box_v2_2(u,0,zeros(3,1),false);
verifyFalse(testCase,valid);verifyEqual(testCase,F,zeros(3,1));verifyEqual(testCase,M,zeros(3,1));
threw=false;
try,decode_feed_box_v2_2(u);catch,threw=true;end
verifyTrue(testCase,threw);
end

function testNonphysicalInertia(testCase)
u=packet();u(7)=1;
threw=false;
try,decode_feed_box_v2_2(u);catch,threw=true;end
verifyTrue(testCase,threw);
end

function u=packet()
u=zeros(30,1);u(1)=.01;u(2:3)=.4751432;u(6)=.034;
u(7:12)=[.0003771;.0005790;.0005900;1e-6;2e-6;3e-6];
u(23:25)=[.001;.002;.003];u(26:28)=[1e-5;2e-5;3e-5];u(30)=20;
end
