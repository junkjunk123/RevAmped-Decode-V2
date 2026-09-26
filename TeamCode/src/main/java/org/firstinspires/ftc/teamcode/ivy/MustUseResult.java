package org.firstinspires.ftc.teamcode.ivy;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

@Target({ElementType.METHOD, ElementType.TYPE})
@Retention(RetentionPolicy.CLASS)
public @interface MustUseResult {
    String value() default "The return value of this method must not be ignored!";
}
