//두들낙서 6강 내용
#include <stdio.h>

int main() {
    printf("%d %d %d %d\n", sizeof(int),sizeof(char),sizeof(float),sizeof(double));

    int a; char b; float c; double d;
    printf("%d %d %d %d\n", sizeof(a),sizeof(b),sizeof(c),sizeof(d));
}
/* sizeof(x) : x의 자료형 크기를 알려줌
x:
    int : 4byte
    char : 1byte
    float : 4byte
    double : 8byte or 변수
*/