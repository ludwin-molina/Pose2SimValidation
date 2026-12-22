import org.opensim.modeling.*

mp = ModelProcessor('Scaled.osim');
mp.append(ModOpRemoveConstraints());  % elimina todos los _con
mp.append(ModOpReplaceJointsWithWelds(jointList));
model = mp.process();



jointList = StdVectorString();
jointList.add('elbow_r');
jointList.add('elbow_l');

jointList.add('acromial_r');
jointList.add('acromial_l');

jointList.add('head_torso');
jointList.add('Abdjnt');
jointList.add('L1_T12_IVD_jnt');
jointList.add('L1_L2_IVD_jnt');
jointList.add('L2_L3_IVD_jnt');
jointList.add('L3_L4_IVDjnt');
jointList.add('L5_S1_IVDjnt');


mp = ModelProcessor('Scaled.osim');
mp.append(ModOpReplaceJointsWithWelds(jointList));

model = mp.process();