/* Copyright 2023 Queensland University of Technology.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

using System;

namespace ROS2
{
    public class ParameterAlreadyDeclaredException : InvalidOperationException
    {
        public ParameterAlreadyDeclaredException(string parameterName)
            : this(parameterName, $"Parameter with name \"{parameterName}\" has already been declared!")
        {
        }

        public ParameterAlreadyDeclaredException(string parameterName, string message)
            : base(message)
        {
            ParameterName = parameterName;
        }

        public ParameterAlreadyDeclaredException(string parameterName, string message, Exception innerException)
            : base(message, innerException)
        {
            ParameterName = parameterName;
        }

        public string ParameterName { get; }
    }
}
