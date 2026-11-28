package org.firstinspires.ftc.teamcode.subsystems.swerve;

import static java.lang.Math.*;

// From https://colab.research.google.com/drive/1ofWlZbAvxW8pC9NSe1fARY5IW9xyu1W2
public final class ControlMath {
    private static final double EPSILON = 1e-9;




    // Compute A
    // Parameter mapping:
    //   L_0 <- L_{0}
    //   L_1 <- L_{1}
    //   L_2 <- L_{2}
    //   L_3 <- L_{3}
    //   T_1 <- T_1
    //   Omega <- \Omega
    //   omega_0 <- \omega_{0}
    //   omega_1 <- \omega_{1}
    //   omega_2 <- \omega_{2}
    //   omega_3 <- \omega_{3}
    //   phi_0 <- \phi_{0}
    //   phi_1 <- \phi_{1}
    //   phi_2 <- \phi_{2}
    //   phi_3 <- \phi_{3}
    //   r_0 <- r_{0}
    //   r_1 <- r_{1}
    //   r_2 <- r_{2}
    //   r_3 <- r_{3}
    //   vecF_1_x <- {\vec{F}_1}_{x}
    //   vecF_1_y <- {\vec{F}_1}_{y}
    //   vecV_x <- {\vec{V}}_{x}
    //   vecV_y <- {\vec{V}}_{y}
    //   vecw_0_x <- {\vec{w}_{0}}_{x}
    //   vecw_0_y <- {\vec{w}_{0}}_{y}
    //   vecw_1_x <- {\vec{w}_{1}}_{x}
    //   vecw_1_y <- {\vec{w}_{1}}_{y}
    //   vecw_2_x <- {\vec{w}_{2}}_{x}
    //   vecw_2_y <- {\vec{w}_{2}}_{y}
    //   vecw_3_x <- {\vec{w}_{3}}_{x}
    //   vecw_3_y <- {\vec{w}_{3}}_{y}
    //   k_0_parallel <- {k_{0}}_{\parallel}
    //   k_0_perp <- {k_{0}}_{\perp}
    //   k_1_parallel <- {k_{1}}_{\parallel}
    //   k_1_perp <- {k_{1}}_{\perp}
    //   k_2_parallel <- {k_{2}}_{\parallel}
    //   k_2_perp <- {k_{2}}_{\perp}
    //   k_3_parallel <- {k_{3}}_{\parallel}
    //   k_3_perp <- {k_{3}}_{\perp}
    public static double[][] A(double L_0, double L_1, double L_2, double L_3, double Omega, double T_1, double k_0_parallel, double k_0_perp, double k_1_parallel, double k_1_perp, double k_2_parallel, double k_2_perp, double k_3_parallel, double k_3_perp, double omega_0, double omega_1, double omega_2, double omega_3, double phi_0, double phi_1, double phi_2, double phi_3, double r_0, double r_1, double r_2, double r_3, double vecF_1_x, double vecF_1_y, double vecV_x, double vecV_y, double vecw_0_x, double vecw_0_y, double vecw_1_x, double vecw_1_y, double vecw_2_x, double vecw_2_y, double vecw_3_x, double vecw_3_y) {
        double _t0 = 2*phi_0;
        double _t1 = cos(_t0);
        double _t2 = _t1*vecV_y;
        double _t3 = _t2*k_0_parallel;
        double _t4 = sin(_t0);
        double _t5 = _t4*vecV_x;
        double _t6 = _t5*k_0_perp;
        double _t7 = _t1*vecw_0_x;
        double _t8 = Omega*k_0_parallel;
        double _t9 = _t7*_t8;
        double _t10 = _t4*vecw_0_y;
        double _t11 = _t10*_t8;
        double _t12 = sin(phi_0);
        double _t13 = k_0_parallel*omega_0*r_0;
        double _t14 = _t12*_t13;
        double _t15 = (1.0/2.0)*r_0*(L_0*L_0)*1.0/(EPSILON + r_0*r_0);
        double _t16 = _t15*omega_0*1.0/(EPSILON + omega_0*omega_0);
        double _t17 = cos(phi_0);
        double _t18 = _t17*_t17;
        double _t19 = k_0_parallel*vecV_x;
        double _t20 = _t18*_t19;
        double _t21 = _t12*_t12;
        double _t22 = k_0_perp*vecV_x;
        double _t23 = _t21*_t22;
        double _t24 = _t4*vecV_y;
        double _t25 = _t24*k_0_parallel;
        double _t26 = (1.0/2.0)*_t25;
        double _t27 = _t24*k_0_perp;
        double _t28 = (1.0/2.0)*_t27;
        double _t29 = _t4*vecw_0_x;
        double _t30 = _t29*_t8;
        double _t31 = _t8*vecw_0_y;
        double _t32 = Omega*k_0_perp;
        double _t33 = _t32*vecw_0_y;
        double _t34 = _t29*_t32;
        double _t35 = _t15*1.0/(EPSILON + omega_0*omega_0);
        double _t36 = 2*phi_1;
        double _t37 = cos(_t36);
        double _t38 = _t37*vecV_y;
        double _t39 = _t38*k_1_parallel;
        double _t40 = sin(_t36);
        double _t41 = _t40*vecV_x;
        double _t42 = _t41*k_1_perp;
        double _t43 = _t37*vecw_1_x;
        double _t44 = Omega*k_1_parallel;
        double _t45 = _t43*_t44;
        double _t46 = _t40*vecw_1_y;
        double _t47 = _t44*_t46;
        double _t48 = sin(phi_1);
        double _t49 = k_1_parallel*omega_1*r_1;
        double _t50 = _t48*_t49;
        double _t51 = (1.0/2.0)*r_1*(L_1*L_1)*1.0/(EPSILON + r_1*r_1);
        double _t52 = _t51*omega_1*1.0/(EPSILON + omega_1*omega_1);
        double _t53 = cos(phi_1);
        double _t54 = _t53*_t53;
        double _t55 = k_1_parallel*vecV_x;
        double _t56 = _t54*_t55;
        double _t57 = _t48*_t48;
        double _t58 = k_1_perp*vecV_x;
        double _t59 = _t57*_t58;
        double _t60 = _t40*vecV_y;
        double _t61 = _t60*k_1_parallel;
        double _t62 = (1.0/2.0)*_t61;
        double _t63 = _t60*k_1_perp;
        double _t64 = (1.0/2.0)*_t63;
        double _t65 = _t40*vecw_1_x;
        double _t66 = _t44*_t65;
        double _t67 = _t44*vecw_1_y;
        double _t68 = Omega*k_1_perp;
        double _t69 = _t68*vecw_1_y;
        double _t70 = _t65*_t68;
        double _t71 = _t51*1.0/(EPSILON + omega_1*omega_1);
        double _t72 = 2*phi_2;
        double _t73 = cos(_t72);
        double _t74 = _t73*vecV_y;
        double _t75 = _t74*k_2_parallel;
        double _t76 = sin(_t72);
        double _t77 = _t76*vecV_x;
        double _t78 = _t77*k_2_perp;
        double _t79 = _t73*vecw_2_x;
        double _t80 = Omega*k_2_parallel;
        double _t81 = _t79*_t80;
        double _t82 = _t76*vecw_2_y;
        double _t83 = _t80*_t82;
        double _t84 = sin(phi_2);
        double _t85 = k_2_parallel*omega_2*r_2;
        double _t86 = _t84*_t85;
        double _t87 = (1.0/2.0)*r_2*(L_2*L_2)*1.0/(EPSILON + r_2*r_2);
        double _t88 = _t87*omega_2*1.0/(EPSILON + omega_2*omega_2);
        double _t89 = cos(phi_2);
        double _t90 = _t89*_t89;
        double _t91 = k_2_parallel*vecV_x;
        double _t92 = _t90*_t91;
        double _t93 = _t84*_t84;
        double _t94 = k_2_perp*vecV_x;
        double _t95 = _t93*_t94;
        double _t96 = _t76*vecV_y;
        double _t97 = _t96*k_2_parallel;
        double _t98 = (1.0/2.0)*_t97;
        double _t99 = _t96*k_2_perp;
        double _t100 = (1.0/2.0)*_t99;
        double _t101 = _t76*vecw_2_x;
        double _t102 = _t101*_t80;
        double _t103 = _t80*vecw_2_y;
        double _t104 = Omega*k_2_perp;
        double _t105 = _t104*vecw_2_y;
        double _t106 = _t101*_t104;
        double _t107 = _t87*1.0/(EPSILON + omega_2*omega_2);
        double _t108 = 2*phi_3;
        double _t109 = cos(_t108);
        double _t110 = _t109*vecV_y;
        double _t111 = _t110*k_3_parallel;
        double _t112 = sin(_t108);
        double _t113 = _t112*vecV_x;
        double _t114 = _t113*k_3_perp;
        double _t115 = _t109*vecw_3_x;
        double _t116 = Omega*k_3_parallel;
        double _t117 = _t115*_t116;
        double _t118 = _t112*vecw_3_y;
        double _t119 = _t116*_t118;
        double _t120 = sin(phi_3);
        double _t121 = k_3_parallel*omega_3*r_3;
        double _t122 = _t120*_t121;
        double _t123 = (1.0/2.0)*r_3*(L_3*L_3)*1.0/(EPSILON + r_3*r_3);
        double _t124 = _t123*omega_3*1.0/(EPSILON + omega_3*omega_3);
        double _t125 = cos(phi_3);
        double _t126 = _t125*_t125;
        double _t127 = k_3_parallel*vecV_x;
        double _t128 = _t126*_t127;
        double _t129 = _t120*_t120;
        double _t130 = k_3_perp*vecV_x;
        double _t131 = _t129*_t130;
        double _t132 = _t112*vecV_y;
        double _t133 = _t132*k_3_parallel;
        double _t134 = (1.0/2.0)*_t133;
        double _t135 = _t132*k_3_perp;
        double _t136 = (1.0/2.0)*_t135;
        double _t137 = _t112*vecw_3_x;
        double _t138 = _t116*_t137;
        double _t139 = _t116*vecw_3_y;
        double _t140 = Omega*k_3_perp;
        double _t141 = _t140*vecw_3_y;
        double _t142 = _t137*_t140;
        double _t143 = _t123*1.0/(EPSILON + omega_3*omega_3);
        double _t144 = _t1*_t22;
        double _t145 = _t1*_t19;
        double _t146 = _t13*_t17;
        double _t147 = _t21*k_0_parallel;
        double _t148 = _t147*vecV_y;
        double _t149 = _t18*k_0_perp;
        double _t150 = _t149*vecV_y;
        double _t151 = _t5*k_0_parallel;
        double _t152 = (1.0/2.0)*_t151;
        double _t153 = (1.0/2.0)*_t6;
        double _t154 = Omega*vecw_0_x;
        double _t155 = _t10*_t32;
        double _t156 = _t37*_t58;
        double _t157 = _t37*_t55;
        double _t158 = _t49*_t53;
        double _t159 = _t57*k_1_parallel;
        double _t160 = _t159*vecV_y;
        double _t161 = _t54*k_1_perp;
        double _t162 = _t161*vecV_y;
        double _t163 = _t41*k_1_parallel;
        double _t164 = (1.0/2.0)*_t163;
        double _t165 = (1.0/2.0)*_t42;
        double _t166 = Omega*vecw_1_x;
        double _t167 = _t46*_t68;
        double _t168 = _t73*_t94;
        double _t169 = _t73*_t91;
        double _t170 = _t85*_t89;
        double _t171 = _t93*k_2_parallel;
        double _t172 = _t171*vecV_y;
        double _t173 = _t90*k_2_perp;
        double _t174 = _t173*vecV_y;
        double _t175 = _t77*k_2_parallel;
        double _t176 = (1.0/2.0)*_t175;
        double _t177 = (1.0/2.0)*_t78;
        double _t178 = Omega*vecw_2_x;
        double _t179 = _t104*_t82;
        double _t180 = _t109*_t130;
        double _t181 = _t109*_t127;
        double _t182 = _t121*_t125;
        double _t183 = _t129*k_3_parallel;
        double _t184 = _t183*vecV_y;
        double _t185 = _t126*k_3_perp;
        double _t186 = _t185*vecV_y;
        double _t187 = _t113*k_3_parallel;
        double _t188 = (1.0/2.0)*_t187;
        double _t189 = (1.0/2.0)*_t114;
        double _t190 = Omega*vecw_3_x;
        double _t191 = _t118*_t140;
        double _t192 = vecw_0_y*vecw_0_y;
        double _t193 = _t4*_t8;
        double _t194 = vecw_0_x*vecw_0_x;
        double _t195 = _t32*_t4;
        double _t196 = 2*vecw_0_y;
        double _t197 = Omega*_t194;
        double _t198 = vecw_1_y*vecw_1_y;
        double _t199 = _t40*_t44;
        double _t200 = vecw_1_x*vecw_1_x;
        double _t201 = _t40*_t68;
        double _t202 = 2*vecw_1_y;
        double _t203 = Omega*_t200;
        double _t204 = vecw_2_y*vecw_2_y;
        double _t205 = _t76*_t80;
        double _t206 = vecw_2_x*vecw_2_x;
        double _t207 = _t104*_t76;
        double _t208 = 2*vecw_2_y;
        double _t209 = Omega*_t206;
        double _t210 = vecw_3_y*vecw_3_y;
        double _t211 = _t112*_t116;
        double _t212 = vecw_3_x*vecw_3_x;
        double _t213 = _t112*_t140;
        double _t214 = 2*vecw_3_y;
        double _t215 = Omega*_t212;
        return new double[][] {
                {
                        _t16*(Omega*_t1*k_0_perp*vecw_0_x + Omega*_t4*k_0_perp*vecw_0_y + _t1*k_0_perp*vecV_y - _t11 - _t14 - _t3 + _t4*k_0_parallel*vecV_x - _t6 - _t9),
                        _t35*(-_t18*_t31 + _t20 - _t21*_t33 + _t23 + _t26 - _t28 + (1.0/2.0)*_t30 - 1.0/2.0*_t34),
                        _t52*(Omega*_t37*k_1_perp*vecw_1_x + Omega*_t40*k_1_perp*vecw_1_y + _t37*k_1_perp*vecV_y - _t39 + _t40*k_1_parallel*vecV_x - _t42 - _t45 - _t47 - _t50),
                        _t71*(-_t54*_t67 + _t56 - _t57*_t69 + _t59 + _t62 - _t64 + (1.0/2.0)*_t66 - 1.0/2.0*_t70),
                        _t88*(Omega*_t73*k_2_perp*vecw_2_x + Omega*_t76*k_2_perp*vecw_2_y + _t73*k_2_perp*vecV_y - _t75 + _t76*k_2_parallel*vecV_x - _t78 - _t81 - _t83 - _t86),
                        _t107*(-_t100 + (1.0/2.0)*_t102 - _t103*_t90 - _t105*_t93 - 1.0/2.0*_t106 + _t92 + _t95 + _t98),
                        _t124*(Omega*_t109*k_3_perp*vecw_3_x + Omega*_t112*k_3_perp*vecw_3_y + _t109*k_3_perp*vecV_y - _t111 + _t112*k_3_parallel*vecV_x - _t114 - _t117 - _t119 - _t122),
                        _t143*(-_t126*_t139 + _t128 - _t129*_t141 + _t131 + _t134 - _t136 + (1.0/2.0)*_t138 - 1.0/2.0*_t142),
                        -vecF_1_x
                },
                {
                        _t16*(_t1*_t31 - _t1*_t33 + _t144 - _t145 + _t146 - _t25 + _t27 - _t30 + _t34),
                        _t35*(-1.0/2.0*_t11 + _t147*_t154 + _t148 + _t149*_t154 + _t150 + _t152 - _t153 + (1.0/2.0)*_t155),
                        _t52*(_t156 - _t157 + _t158 + _t37*_t67 - _t37*_t69 - _t61 + _t63 - _t66 + _t70),
                        _t71*(_t159*_t166 + _t160 + _t161*_t166 + _t162 + _t164 - _t165 + (1.0/2.0)*_t167 - 1.0/2.0*_t47),
                        _t88*(-_t102 + _t103*_t73 - _t105*_t73 + _t106 + _t168 - _t169 + _t170 - _t97 + _t99),
                        _t107*(_t171*_t178 + _t172 + _t173*_t178 + _t174 + _t176 - _t177 + (1.0/2.0)*_t179 - 1.0/2.0*_t83),
                        _t124*(_t109*_t139 - _t109*_t141 - _t133 + _t135 - _t138 + _t142 + _t180 - _t181 + _t182),
                        _t143*(-1.0/2.0*_t119 + _t183*_t190 + _t184 + _t185*_t190 + _t186 + _t188 - _t189 + (1.0/2.0)*_t191),
                        -vecF_1_y
                },
                {
                        _t16*(_t14*vecw_0_y + _t144*vecw_0_x - _t145*vecw_0_x + _t146*vecw_0_x - _t151*vecw_0_y + _t192*_t193 - _t192*_t195 - _t193*_t194 + _t194*_t195 - _t196*_t32*_t7 + _t196*_t9 - _t2*k_0_perp*vecw_0_y - _t25*vecw_0_x + _t27*vecw_0_x + _t3*vecw_0_y + _t6*vecw_0_y),
                        _t35*(-_t11*vecw_0_x + _t147*_t197 + _t148*vecw_0_x + _t149*_t197 + _t150*vecw_0_x + _t152*vecw_0_x - _t153*vecw_0_x + _t155*vecw_0_x + _t18*_t192*_t8 + _t192*_t21*_t32 - _t20*vecw_0_y - _t23*vecw_0_y - _t26*vecw_0_y + _t28*vecw_0_y),
                        _t52*(_t156*vecw_1_x - _t157*vecw_1_x + _t158*vecw_1_x - _t163*vecw_1_y + _t198*_t199 - _t198*_t201 - _t199*_t200 + _t200*_t201 - _t202*_t43*_t68 + _t202*_t45 - _t38*k_1_perp*vecw_1_y + _t39*vecw_1_y + _t42*vecw_1_y + _t50*vecw_1_y - _t61*vecw_1_x + _t63*vecw_1_x),
                        _t71*(_t159*_t203 + _t160*vecw_1_x + _t161*_t203 + _t162*vecw_1_x + _t164*vecw_1_x - _t165*vecw_1_x + _t167*vecw_1_x + _t198*_t44*_t54 + _t198*_t57*_t68 - _t47*vecw_1_x - _t56*vecw_1_y - _t59*vecw_1_y - _t62*vecw_1_y + _t64*vecw_1_y),
                        _t88*(-_t104*_t208*_t79 + _t168*vecw_2_x - _t169*vecw_2_x + _t170*vecw_2_x - _t175*vecw_2_y + _t204*_t205 - _t204*_t207 - _t205*_t206 + _t206*_t207 + _t208*_t81 - _t74*k_2_perp*vecw_2_y + _t75*vecw_2_y + _t78*vecw_2_y + _t86*vecw_2_y - _t97*vecw_2_x + _t99*vecw_2_x),
                        _t107*(_t100*vecw_2_y + _t104*_t204*_t93 + _t171*_t209 + _t172*vecw_2_x + _t173*_t209 + _t174*vecw_2_x + _t176*vecw_2_x - _t177*vecw_2_x + _t179*vecw_2_x + _t204*_t80*_t90 - _t83*vecw_2_x - _t92*vecw_2_y - _t95*vecw_2_y - _t98*vecw_2_y),
                        _t124*(-_t110*k_3_perp*vecw_3_y + _t111*vecw_3_y + _t114*vecw_3_y - _t115*_t140*_t214 + _t117*_t214 + _t122*vecw_3_y - _t133*vecw_3_x + _t135*vecw_3_x + _t180*vecw_3_x - _t181*vecw_3_x + _t182*vecw_3_x - _t187*vecw_3_y + _t210*_t211 - _t210*_t213 - _t211*_t212 + _t212*_t213),
                        _t143*(_t116*_t126*_t210 - _t119*vecw_3_x - _t128*vecw_3_y + _t129*_t140*_t210 - _t131*vecw_3_y - _t134*vecw_3_y + _t136*vecw_3_y + _t183*_t215 + _t184*vecw_3_x + _t185*_t215 + _t186*vecw_3_x + _t188*vecw_3_x - _t189*vecw_3_x + _t191*vecw_3_x),
                        -T_1
                }
        };
    }







    // Compute c
    // Parameter mapping:
    //   L_0 <- L_{0}
    //   L_1 <- L_{1}
    //   L_2 <- L_{2}
    //   L_3 <- L_{3}
    //   Omega <- \Omega
    //   omega_0 <- \omega_{0}
    //   omega_1 <- \omega_{1}
    //   omega_2 <- \omega_{2}
    //   omega_3 <- \omega_{3}
    //   phi_0 <- \phi_{0}
    //   phi_1 <- \phi_{1}
    //   phi_2 <- \phi_{2}
    //   phi_3 <- \phi_{3}
    //   b <- b
    //   r_0 <- r_{0}
    //   r_1 <- r_{1}
    //   r_2 <- r_{2}
    //   r_3 <- r_{3}
    //   vecV_x <- {\vec{V}}_{x}
    //   vecV_y <- {\vec{V}}_{y}
    //   vecw_0_x <- {\vec{w}_{0}}_{x}
    //   vecw_0_y <- {\vec{w}_{0}}_{y}
    //   vecw_1_x <- {\vec{w}_{1}}_{x}
    //   vecw_1_y <- {\vec{w}_{1}}_{y}
    //   vecw_2_x <- {\vec{w}_{2}}_{x}
    //   vecw_2_y <- {\vec{w}_{2}}_{y}
    //   vecw_3_x <- {\vec{w}_{3}}_{x}
    //   vecw_3_y <- {\vec{w}_{3}}_{y}
    //   k_0_parallel <- {k_{0}}_{\parallel}
    //   k_0_perp <- {k_{0}}_{\perp}
    //   k_1_parallel <- {k_{1}}_{\parallel}
    //   k_1_perp <- {k_{1}}_{\perp}
    //   k_2_parallel <- {k_{2}}_{\parallel}
    //   k_2_perp <- {k_{2}}_{\perp}
    //   k_3_parallel <- {k_{3}}_{\parallel}
    //   k_3_perp <- {k_{3}}_{\perp}
    public static double[][] c(double L_0, double L_1, double L_2, double L_3, double Omega, double b, double k_0_parallel, double k_0_perp, double k_1_parallel, double k_1_perp, double k_2_parallel, double k_2_perp, double k_3_parallel, double k_3_perp, double omega_0, double omega_1, double omega_2, double omega_3, double phi_0, double phi_1, double phi_2, double phi_3, double r_0, double r_1, double r_2, double r_3, double vecV_x, double vecV_y, double vecw_0_x, double vecw_0_y, double vecw_1_x, double vecw_1_y, double vecw_2_x, double vecw_2_y, double vecw_3_x, double vecw_3_y) {
        double _t0 = cos(phi_3);
        double _t1 = _t0*_t0;
        double _t2 = _t1*k_3_parallel;
        double _t3 = _t2*vecV_x;
        double _t4 = sin(phi_3);
        double _t5 = _t4*_t4;
        double _t6 = _t5*k_3_perp;
        double _t7 = _t6*vecV_x;
        double _t8 = k_3_parallel*vecV_y;
        double _t9 = sin(2*phi_3);
        double _t10 = (1.0/2.0)*_t9;
        double _t11 = _t10*_t8;
        double _t12 = k_3_perp*vecV_y;
        double _t13 = _t10*_t12;
        double _t14 = Omega*vecw_3_x;
        double _t15 = _t10*_t14;
        double _t16 = Omega*vecw_3_y;
        double _t17 = L_3*L_3;
        double _t18 = omega_0*omega_1*r_0*r_1;
        double _t19 = omega_2*r_2;
        double _t20 = _t18*_t19;
        double _t21 = _t17*_t20;
        double _t22 = cos(phi_2);
        double _t23 = _t22*_t22;
        double _t24 = _t23*k_2_parallel;
        double _t25 = _t24*vecV_x;
        double _t26 = sin(phi_2);
        double _t27 = _t26*_t26;
        double _t28 = _t27*k_2_perp;
        double _t29 = _t28*vecV_x;
        double _t30 = k_2_parallel*vecV_y;
        double _t31 = sin(2*phi_2);
        double _t32 = (1.0/2.0)*_t31;
        double _t33 = _t30*_t32;
        double _t34 = k_2_perp*vecV_y;
        double _t35 = _t32*_t34;
        double _t36 = Omega*vecw_2_x;
        double _t37 = _t32*_t36;
        double _t38 = Omega*vecw_2_y;
        double _t39 = L_2*L_2;
        double _t40 = omega_3*r_3;
        double _t41 = _t18*_t39*_t40;
        double _t42 = cos(phi_1);
        double _t43 = _t42*_t42;
        double _t44 = _t43*k_1_parallel;
        double _t45 = _t44*vecV_x;
        double _t46 = sin(phi_1);
        double _t47 = _t46*_t46;
        double _t48 = _t47*k_1_perp;
        double _t49 = _t48*vecV_x;
        double _t50 = k_1_parallel*vecV_y;
        double _t51 = sin(2*phi_1);
        double _t52 = (1.0/2.0)*_t51;
        double _t53 = _t50*_t52;
        double _t54 = k_1_perp*vecV_y;
        double _t55 = _t52*_t54;
        double _t56 = Omega*vecw_1_x;
        double _t57 = _t52*_t56;
        double _t58 = Omega*vecw_1_y;
        double _t59 = L_1*L_1;
        double _t60 = _t19*_t40;
        double _t61 = _t59*_t60*omega_0*r_0;
        double _t62 = cos(phi_0);
        double _t63 = _t62*_t62;
        double _t64 = _t63*k_0_parallel;
        double _t65 = _t64*vecV_x;
        double _t66 = sin(phi_0);
        double _t67 = _t66*_t66;
        double _t68 = _t67*k_0_perp;
        double _t69 = _t68*vecV_x;
        double _t70 = k_0_parallel*vecV_y;
        double _t71 = sin(2*phi_0);
        double _t72 = (1.0/2.0)*_t71;
        double _t73 = _t70*_t72;
        double _t74 = k_0_perp*vecV_y;
        double _t75 = _t72*_t74;
        double _t76 = Omega*vecw_0_x;
        double _t77 = _t72*_t76;
        double _t78 = Omega*vecw_0_y;
        double _t79 = L_0*L_0;
        double _t80 = _t60*_t79*omega_1*r_1;
        double _t81 = _t79*k_0_parallel;
        double _t82 = _t59*k_1_parallel;
        double _t83 = _t39*k_2_parallel;
        double _t84 = _t17*k_3_parallel;
        double _t85 = _t20*_t40;
        double _t86 = (1.0/2.0)*b*omega_0*omega_1*omega_2*omega_3*r_0*r_1*r_2*r_3*1.0/(EPSILON + omega_0*omega_0)*1.0/(EPSILON + omega_1*omega_1)*1.0/(EPSILON + omega_2*omega_2)*1.0/(EPSILON + omega_3*omega_3)*1.0/(EPSILON + r_0*r_0)*1.0/(EPSILON + r_1*r_1)*1.0/(EPSILON + r_2*r_2)*1.0/(EPSILON + r_3*r_3);
        double _t87 = _t5*_t8;
        double _t88 = _t1*_t12;
        double _t89 = _t10*vecV_x;
        double _t90 = _t89*k_3_parallel;
        double _t91 = _t89*k_3_perp;
        double _t92 = _t5*k_3_parallel;
        double _t93 = _t1*k_3_perp;
        double _t94 = _t10*_t16;
        double _t95 = _t27*_t30;
        double _t96 = _t23*_t34;
        double _t97 = _t32*vecV_x;
        double _t98 = _t97*k_2_parallel;
        double _t99 = _t97*k_2_perp;
        double _t100 = _t27*k_2_parallel;
        double _t101 = _t23*k_2_perp;
        double _t102 = _t32*_t38;
        double _t103 = _t47*_t50;
        double _t104 = _t43*_t54;
        double _t105 = _t52*vecV_x;
        double _t106 = _t105*k_1_parallel;
        double _t107 = _t105*k_1_perp;
        double _t108 = _t47*k_1_parallel;
        double _t109 = _t43*k_1_perp;
        double _t110 = _t52*_t58;
        double _t111 = _t67*_t70;
        double _t112 = _t63*_t74;
        double _t113 = _t72*vecV_x;
        double _t114 = _t113*k_0_parallel;
        double _t115 = _t113*k_0_perp;
        double _t116 = _t67*k_0_parallel;
        double _t117 = _t63*k_0_perp;
        double _t118 = _t72*_t78;
        double _t119 = _t66*_t81;
        double _t120 = _t46*_t82;
        double _t121 = _t26*_t83;
        double _t122 = _t4*_t84;
        double _t123 = Omega*(vecw_3_x*vecw_3_x);
        double _t124 = Omega*(vecw_3_y*vecw_3_y);
        double _t125 = _t16*_t9*vecw_3_x;
        double _t126 = Omega*(vecw_2_x*vecw_2_x);
        double _t127 = Omega*(vecw_2_y*vecw_2_y);
        double _t128 = _t31*_t38*vecw_2_x;
        double _t129 = Omega*(vecw_1_x*vecw_1_x);
        double _t130 = Omega*(vecw_1_y*vecw_1_y);
        double _t131 = _t51*_t58*vecw_1_x;
        double _t132 = Omega*(vecw_0_x*vecw_0_x);
        double _t133 = Omega*(vecw_0_y*vecw_0_y);
        double _t134 = _t71*_t78*vecw_0_x;
        return new double[][] {
                { _t86*(_t21*(_t11 - _t13 + _t15*k_3_parallel - _t15*k_3_perp - _t16*_t2 - _t16*_t6 + _t3 + _t7) + _t41*(-_t24*_t38 + _t25 - _t28*_t38 + _t29 + _t33 - _t35 + _t37*k_2_parallel - _t37*k_2_perp) + _t61*(-_t44*_t58 + _t45 - _t48*_t58 + _t49 + _t53 - _t55 + _t57*k_1_parallel - _t57*k_1_perp) + _t80*(-_t64*_t78 + _t65 - _t68*_t78 + _t69 + _t73 - _t75 + _t77*k_0_parallel - _t77*k_0_perp) - _t85*(_t0*_t84 + _t22*_t83 + _t42*_t82 + _t62*_t81)) },
                { _t86*(_t21*(_t14*_t92 + _t14*_t93 + _t87 + _t88 + _t90 - _t91 - _t94*k_3_parallel + _t94*k_3_perp) + _t41*(_t100*_t36 + _t101*_t36 - _t102*k_2_parallel + _t102*k_2_perp + _t95 + _t96 + _t98 - _t99) + _t61*(_t103 + _t104 + _t106 - _t107 + _t108*_t56 + _t109*_t56 - _t110*k_1_parallel + _t110*k_1_perp) + _t80*(_t111 + _t112 + _t114 - _t115 + _t116*_t76 + _t117*_t76 - _t118*k_0_parallel + _t118*k_0_perp) - _t85*(_t119 + _t120 + _t121 + _t122)) },
                { _t86*(_t21*(-_t11*vecw_3_y + _t123*_t92 + _t123*_t93 + _t124*_t2 + _t124*_t6 - _t125*k_3_parallel + _t125*k_3_perp + _t13*vecw_3_y - _t3*vecw_3_y - _t7*vecw_3_y + _t87*vecw_3_x + _t88*vecw_3_x + _t90*vecw_3_x - _t91*vecw_3_x) + _t41*(_t100*_t126 + _t101*_t126 + _t127*_t24 + _t127*_t28 - _t128*k_2_parallel + _t128*k_2_perp - _t25*vecw_2_y - _t29*vecw_2_y - _t33*vecw_2_y + _t35*vecw_2_y + _t95*vecw_2_x + _t96*vecw_2_x + _t98*vecw_2_x - _t99*vecw_2_x) + _t61*(_t103*vecw_1_x + _t104*vecw_1_x + _t106*vecw_1_x - _t107*vecw_1_x + _t108*_t129 + _t109*_t129 + _t130*_t44 + _t130*_t48 - _t131*k_1_parallel + _t131*k_1_perp - _t45*vecw_1_y - _t49*vecw_1_y - _t53*vecw_1_y + _t55*vecw_1_y) + _t80*(_t111*vecw_0_x + _t112*vecw_0_x + _t114*vecw_0_x - _t115*vecw_0_x + _t116*_t132 + _t117*_t132 + _t133*_t64 + _t133*_t68 - _t134*k_0_parallel + _t134*k_0_perp - _t65*vecw_0_y - _t69*vecw_0_y - _t73*vecw_0_y + _t75*vecw_0_y) + _t85*(_t0*_t17*k_3_parallel*vecw_3_y - _t119*vecw_0_x - _t120*vecw_1_x - _t121*vecw_2_x - _t122*vecw_3_x + _t22*_t39*k_2_parallel*vecw_2_y + _t42*_t59*k_1_parallel*vecw_1_y + _t62*_t79*k_0_parallel*vecw_0_y)) }
        };
    }



}