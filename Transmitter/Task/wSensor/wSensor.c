/**************************************************************************
	@file    wAltitude.c
	@version V1.0
	@date    2022.10.03

	载体坐标系选用东北天(ENU)，东为x，北为y，天为z，北向为机头
	x轴：俯仰角，y轴：横滚角，z轴：偏航角
	大地坐标系n，	载体坐标系b
	Un绕ZXY轴旋转得到Ub
	Ub = Cy * Cx * Cz * Un，
	Un为大地坐标系下的坐标，Cxyz为绕xyz轴的旋转矩阵
		 [cosγ   0 -sinγ]
	Cy = [ 0     1   0  ]
		 [sinγ   0  cosγ]
		 [ 1     0   0  ]
	Cx = [ 0   cosθ sinθ]
		 [ 0  -sinθ cosθ]
		 [cosψ -sinψ  0	]
	Cz = [sinψ  cosψ  0 ]
		 [ 0     0    1 ]

	大地坐标系到载体坐标系的方向余弦矩阵
	γ:roll θ:pitch ψ:yaw
						[cosγ*cosψ+sinψ*sinθ*sinγ   -cosγ*sinψ+sinγ*cosψ*sinθ   -sinγ*cosθ]
	Cn->b =	Cy*Cx*Cz =  [       sinψ*cosθ                   cosψ*cosθ              sinθ	  ]
						[sinγ*cosψ-cosγ*sinψ*sinθ	-sinγ*sinψ-cosγ*cosψ*sinθ    cosγ*cosθ]

	Cb->n = (cn->b)T
**************************************************************************/
#include <math.h>
#include "wSystem.h"

#include "wAlgrithm.h"
#include "wEularQ.h"
#include "wTask.h"
#include "ANO_DT.h"
