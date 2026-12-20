#ifndef MID360S_PREPROCESSOR_H_
#define MID360S_PREPROCESSOR_H_

#include <livox_preprocess/livox_preprocessor.h>

// FAST-LIVO2 沿用原类名。实现已经抽到 livox_preprocess，这里只固定 Mid-360S 配置。
class Mid360sPreprocessor : public LivoxPreprocessor
{
public:
  Mid360sPreprocessor() : LivoxPreprocessor(livoxLivoConfig()) {}
};
typedef std::shared_ptr<Mid360sPreprocessor> Mid360sPreprocessorPtr;

#endif  // MID360S_PREPROCESSOR_H_
