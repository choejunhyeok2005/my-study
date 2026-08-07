//두들낙서 3강의  내용
#include <stdio.h>
#include <iostream>
#include <windows.h> // SetConsoleOutputCP 함수 사용
int main() {
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);


    // %d : 정수형
    printf("%d + %d = %d\n", 5, 5, 10);
    // %f : 실수형
    printf("%f\n", 3.14);
    printf("%.2f\n", 3.141592);
    // %g : 일반적인 실수형(지수형태도 출력)
    printf("%g\n", 3.141592);
    printf("%.3g\n", 41241341.23454135);
    // %C : 문자형(알파벳,숫자,몇몇 기호)
    printf("%c\n", 'A');
    // %s : 문자열형
    printf("%s\n", "안녕");
}
/*%s로 한국어 표현할떄 
#include <iostream> 
#include <windows.h> // SetConsoleOutputCP 함수 사용
작성하고 main 뒤에   
SetConsoleOutputCP(CP_UTF8);
SetConsoleCP(CP_UTF8);
써주기*/
